# 15 · 统一轨迹控制器

> 一套控制器跟踪三种场景的所有轨迹来源，取代原来的
> `d1_controller`（纯追踪）和 SCAN 的 `closed_loop_controller`。

---

## 一、为什么统一

原来有两个控制器，各自绑死一种轨迹格式：

| 控制器 | 输入 | 问题 |
|---|---|---|
| `d1_controller` | `nav_msgs/Path` 折线 | 只有距离前视，无时间维度 |
| SCAN `closed_loop_controller` | `scan_planner_msgs/Bspline` | 只能用 B 样条，不能跟踪折线 |

**两者都发 `/cmd_vel`，不能共存。** 换一个场景就要换一套控制逻辑，
而且各自的缺陷（下面的"历史问题"）无法共享修复。

统一的思路：**把轨迹抽象成"带时间的点序列"，控制器只实现一次跟踪。**

---

## 二、统一的数据格式

```text
go2w_nav_msgs/TimedTrajectory
├── header            frame_id + stamp（t=0 的参考时刻）
├── points[]
├── times[]           points[i] 在 times[i] 秒到达（严格递增）
├── goal_yaw          终点朝向（NaN = 不要求）
├── cruise_speed      巡航速度（m/s）
├── traj_id           轨迹序号，重规划时递增
└── source            1=A*折线 2=SCAN B样条 3=高德路线
```

### 三种来源如何适配

| 来源 | 适配方式 | 时间参数 |
|---|---|---|
| 全局 A\* 折线 | `paramPolyline()` | 按**弧长 / 巡航速度**推算每个点的到达时刻 |
| SCAN B 样条 | `evaluateDeBoorT()` 采样 | 直接取样条自身的参数域 |
| 室外高德路线 | `paramPolyline()` | 同 A\*，速度按 GPS 精度下调 |

**这是整个设计的关键**：折线没有时间概念，但可以用"恒定巡航速度"
赋予它时间维度。这样控制器不需要区分"这是折线还是样条"。

---

## 三、跟踪算法

### 3.1 时间前视（不是距离前视）

```cpp
// 期望朝向 = 从"当前轨迹点"指向"time_forward 秒后的轨迹点"
t_look = min(duration, t_now + time_forward);   // time_forward = 0.8 s
direction = position(t_look) - position(t_now);
yaw_desired = atan2(direction);
```

**为什么不用固定距离（如 0.45 m）**：

| | 固定距离 | 时间前视 |
|---|---|---|
| 低速 | 目标很近，方向抖，频繁修正 | 目标相对更远，方向稳 |
| 高速 | 目标很近，来不及转 | 目标自动更远，提前转向 |
| 速度变化 | 前视距离不变，行为突变 | 前视距离随速度自动调整 |

### 3.2 大角度先原地转

```cpp
if (|yaw_error| > heading_error_threshold) {   // 0.8 rad ≈ 46°
    只发角速度，vx = vy = 0
    并且【不推进 exec_time】
    return;
}
```

**"不推进 exec_time"很关键**：如果一边转一边推进轨迹时间，
机器人会在原地转的时候"追不上"轨迹，转完就发现目标已经跑到很前面了。

### 3.3 速度 = 前馈 + 反馈

```cpp
v_world = v_trajectory(t) + kp_pos * (p_trajectory(t) - p_robot)
v_world = clamp_norm(v_world, max(max_vx, max_vy))
v_body  = R(-yaw) * v_world
```

- **前馈** `v_trajectory`：轨迹本身的速度，保证跟随节奏；
- **反馈** `kp_pos * 位置误差`：消除累积偏差；
- **限幅在范数上**：不是分别限 vx/vy，否则合成速度会超限。

### 3.4 重规划对齐（修掉一个老 bug）

```cpp
// 新轨迹到达时
exec_time_ = closestTime(new_traj, current_pose);   // ✅ 对齐到最近点
// 而不是
exec_time_ = 0.0;                                    // ❌ 重置为 0
```

**为什么这是老 bug 的根因**：

SCAN 的控制器每次收到新轨迹都把 `exec_time_ = 0`，而 SCAN 每秒重规划一次。
于是控制器每秒都"跳回轨迹起点"，配合轨迹时长的剧烈变化（实测 1.8s ~ 83.8s），
机器人就表现为**原地乱转或不前进**。

---

## 四、安全层（原控制器缺失的部分）

控制器的判断顺序：

```text
① 手动优先
   /web_cmd_vel 在 manual_timeout(0.5s) 内有非零输入 → 直接用它，返回

② 安全门控（任一不过 → 停车）
   · /navigation/localization_valid 且 < 1.5s      （require_localization）
   · /go2w_cmd_enabled 且 < 1.5s                   （require_bridge_enabled）
   · 轨迹在 trajectory_timeout(3s) 内更新过

③ 姿态可用
   TF map→base_link 能查到，否则停车

④ 正常跟踪
```

**每一步都发 `/cmd_vel`（零速）**，不会出现"既不输出也不停车"的空档。

### 状态输出

```json
{"mode":"track|rotate|finished|blocked|idle|manual","vx":0.021,"wz":0.0,"reason":"..."}
```

发布在 `/controller/status`，网页可以直接显示"现在为什么不动"。

---

## 五、参数

```yaml
# 跟踪
time_forward: 0.8                # 时间前视（秒）
heading_error_threshold: 0.8     # 大角度先转阈值（rad，0.8≈46°）
kp_pos: 0.8
kp_yaw: 1.5
max_vx: 0.35                     # Go2-W 保守值
max_vy: 0.10                     # 轮腿侧移生硬，压到很低
max_vyaw: 0.6
finish_dist: 0.15
goal_yaw_tolerance: 0.15

# 平滑
smooth_cmd_vel: true
max_lin_accel: 0.6
max_ang_accel: 1.5
cmd_filter_alpha: 0.35

# 安全
manual_timeout: 0.5              # 手动指令超时后交还自主
require_localization: true
require_bridge_enabled: true
trajectory_timeout: 3.0
```

适配器参数：

```yaml
source: "path"                   # path | bspline
cruise_speed: 0.35               # 折线参数化速度
min_spacing: 0.05                # 丢弃过近点
bspline_sample_dt: 0.1
```

---

## 六、启动

```bash
cd /home/pc/go2w_nav_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# 全局 A* 折线
ros2 launch go2w_nav_controller controller.launch.py \
  source:=path cruise_speed:=0.35

# SCAN B 样条（需先 source SCAN-Planner/install）
source SCAN-Planner/install/setup.bash
ros2 launch go2w_nav_controller controller.launch.py \
  source:=bspline cruise_speed:=0.35
```

**注意**：

- `source:=bspline` 需要编译时找到 `scan_planner_msgs` 和 `bspline_opt`，
  否则该模式会在启动时报错（编译日志会提示 `B-spline input disabled`）。
- 启动后**不要**再启动 `d1_controller` 或 SCAN 的 `closed_loop_controller`，
  否则多个节点同时发 `/cmd_vel`。

---

## 七、测试

### 单元测试（18 项，纯算法）

```bash
colcon test --packages-select go2w_nav_controller
```

覆盖：

| 类别 | 用例 |
|---|---|
| 轨迹校验 | 点数不足、时间非递增 |
| 插值 | 端点、中点、越界钳制、速度计算 |
| **重规划对齐** | 最近点不在 0（核心修复验证）|
| 时间前视 | 直线前进方向正确、退化时回退当前朝向 |
| 原地转 | 达标时只发角速度、**不推进时间** |
| 横向误差 | 偏左时向 -y 修正且不超限 |
| 终点 | 到达后零速、规划器标志强制停、朝向对齐 |
| 平滑 | 零速绕过、阶跃限幅、无超调 |
| **闭环仿真** | 机器人沿 6 m 直线收敛，横向偏差 < 0.5 m |

### 端到端测试（4 项）

```bash
# 终端 1
ros2 launch go2w_nav_controller controller.launch.py source:=path
# 终端 2
export ROS_DOMAIN_ID=<同上>
python3 scripts/test_unified_controller_e2e.py
```

实测输出：

```text
[1] 定位有效 + 桥使能 + 有路径 → vx=0.021 ✔ 正在跟踪轨迹
[2] 定位失效 → vx=0.000 ✔ 已停车
[3] 桥禁用 → vx=0.000 ✔ 已停车
[4] 手动指令 → vx=0.120 wz=0.200 ✔ 手动优先生效
结论: ✅ 全部通过
```

`vx=0.021`（而非 0.35）正是平滑生效的证据：20 Hz × 0.6 m/s² 的斜率限制。

---

## 八、与其他模块的关系

```text
全局 A* (jie_path_node)
      ↓ /planned_path
      └──────────────┐
                     ↓
        trajectory_adapter (source=path)
                     ↓ /local_trajectory
SCAN (scan_planner_node)             trajectory_controller
      ↓ /planning/bspline            ↓ /cmd_vel
      └──→ trajectory_adapter ───────┤
           (source=bspline)          ↓
                              go2w_cmd_bridge → Go2-W
```

**同一时刻只有一个 source 生效**（由 adapter 的 `source` 参数决定）。

---

## 九、待完成

| 项 | 说明 |
|---|---|
| **接入 launch** | 替换 `workbench_navigation.launch.py` 里的 `d1_controller` / SCAN 控制器 |
| **工作台控制** | 网页显示 `/controller/status`，切换 source 不用重启 |
| **实机验证** | 目前仅离线测试 |
| **路径重发策略** | 规划器需按 `trajectory_timeout` 内周期重发，否则控制器判定轨迹过期 |
| **室外高德路线** | 适配器已支持折线，等待室外场景实现 |
