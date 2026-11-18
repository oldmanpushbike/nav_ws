# 07 · SCAN-Planner 移植（实时避障）

## 为什么需要它

**当前系统没有实时避障**：

```
全局 A* → 固定路径 → 纯追踪 → /cmd_vel
                ↓
        遇到障碍：无检测、无法避开
```

SCAN-Planner 提供：**实时点云 → 滑动栅格 → 局部重规划 → 平滑轨迹**。

---

## SCAN 是什么

**论文**：SCAN-Planner: Spatial Collision-Aware Local Planning for Route-Guided Long-Range Quadruped Navigation

**本质**：**局部规划器**，不是完整导航系统。

| 提供 | 不提供 |
|---|---|
| ✅ 实时滑动栅格（概率占据） | ❌ 全局路径规划 |
| ✅ 局部 A\* + B样条优化 | ❌ 定位 |
| ✅ 时间前视跟踪（0.8 s） | ❌ 地图持久化 |

**技术来源**：EGO-Planner（浙大）+ ROG-Map（港大）+ Elevator-LIO

---

## 仓库位置与状态

```
/home/pc/go2w_nav_ws/SCAN-Planner
分支：ros2-community（HEAD d0b921c）
```

### 编译状态：✅ 全部通过

| 包 | 编译 | 耗时 |
|---|---|---|
| `scan_planner_msgs` | ✅ | 8.4 s |
| `plan_env` | ✅ | 24.6 s |
| `path_searching` | ✅ | 14.4 s |
| `bspline_opt` | ✅ | 32.8 s |
| `traj_utils` | ✅ | 18.5 s |
| `scan_planner` | ✅ | 52.3 s |

### 编译时改的 2 处

```diff
# src/planner/plan_env/include/plan_env/grid_map.h
- #include <cv_bridge/cv_bridge.h>
+ #include <cv_bridge/cv_bridge.hpp>     # Jazzy API 差异

# src/planner/plan_manage/package.xml（注释 5 个仿真依赖）
<exec_depend>go2_description</exec_depend>
<exec_depend>local_sensing_node</exec_depend>
<exec_depend>map_generator</exec_depend>
<exec_depend>mockamap</exec_depend>
<exec_depend>odom_visualization</exec_depend>
```

### 编译命令（必须按依赖顺序）

```bash
cd /home/pc/go2w_nav_ws/SCAN-Planner
source /opt/ros/jazzy/setup.bash

colcon build --packages-select scan_planner_msgs
source install/setup.bash
colcon build --packages-select plan_env path_searching
colcon build --packages-select bspline_opt
colcon build --packages-select traj_utils
colcon build --packages-select scan_planner
```

**注意**：`plan_manage` 目录里的包名是 **`scan_planner`**。

---

## 运行验证：✅ 避障有效

**测试方法**：直接启动 `scan_planner_node`，发布模拟 odom + 点云 + 目标。

**场景**：x=5 处放一堵墙，目标设在 x=8（墙后面）。

**结果**：

```
[FSM]: state: INIT → EXEC_TRAJ
[rebo replan]: start: 0 0 0.4, goal: 4.38 0 0.4
[WARN] Local target was adjusted to a nearby collision-free point
final_plan_success=1
优化耗时: 0.95 ms
```

**关键**：**目标从 8.0 被自动调整到 4.38（墙前 0.6 m）**，不会穿墙。

| 指标 | 结果 |
|---|---|
| 规划耗时 | **0.95 ms**（无 GPU） |
| 重规划周期 | 1 s（`thresh_replan: 1.0`） |
| 避障行为 | ✅ 目标自动调整 |

---

## 接口清单

### 输入

| 话题 | 类型 | 说明 | 你的对应 |
|---|---|---|---|
| `body_pose` | `Odometry` | 机体位姿 | TF `map→body` |
| `sensor_pose` | `Odometry` | 雷达位姿 | TF `map→livox_frame` |
| `cloud` | `PointCloud2` | **机体系点云** | ✅ `/cloud_registered_body`（`body` 系） |
| `initial_path` | `Path` | 参考路径（mode 3） | ✅ `/planned_path` |
| `move_base_simple/goal` | `PoseStamped` | 目标点（mode 1） | 可选 |

### 输出

| 话题 | 类型 | 说明 |
|---|---|---|
| `planning/bspline` | `Bspline` | 优化后轨迹 |
| `cmd_vel` | `Twist` | 速度指令 |
| `grid_map/occupancy` | `PointCloud2` | 局部栅格可视化 |

### 三种模式（`fsm.navi_mode`）

| 值 | 用途 | 说明 |
|---|---|---|
| 1 | RViz 点目标 | 最终目标，局部自己找路 |
| 2 | 预设 keypoints | 多层关键点 |
| **3** | **参考路径 + 局部避障** | **推荐** ← 接你的 A\* |

---

## 关键发现：点云话题已存在

**`/cloud_registered_body` 由 FAST-LIO 直接发布**（`laserMapping.cpp:544-559`）：

```cpp
void publish_frame_body(...)
{
    for (i...) RGBpointBodyLidarToIMU(&feats_undistort->points[i], &laserCloudIMUBody->points[i]);
    laserCloudmsg.header.frame_id = "body";        // ← body 系
    pubLaserCloudFull_body->publish(laserCloudmsg);
}
```

**参数**：`publish.scan_bodyframe_pub_en`，默认 `true`。

**结论**：**不需要写点云坐标变换节点**，直接 remap 即可。

---

## 关键参数

### 地图

```yaml
grid_map.resolution: 0.05              # 5 cm 栅格
grid_map.sliding_map_size_x: 10.0      # 10×10×5 m 滑动窗口
grid_map.sliding_map_size_y: 10.0
grid_map.sliding_map_size_z: 5.0
grid_map.map_sliding_thresh: 0.2       # 机器人移动 0.2m 时滑动
grid_map.double_cylinder_radius: 0.25  # 碰撞圆柱半径
grid_map.double_cylinder_offset: 0.18  # 双圆柱偏移
grid_map.body_height: 0.4
grid_map.obstacles_inflation_z_up: 0.1
grid_map.obstacles_inflation_z_down: 0.4
grid_map.cloud_is_world: false         # 机体系点云 ← 关键
```

### 规划

```yaml
max_vel: 0.75
max_acc: 0.5
planning_horizon: 3.5           # 规划视野
fsm.thresh_replan: 1.0          # 重规划周期（秒）
fsm.fail_safe: true
```

### 跟踪

```yaml
closed_loop_controller.time_forward: 0.8     # 时间前视（秒）← 关键
closed_loop_controller.heading_error_threshold: 0.8
closed_loop_controller.kp_pos: 0.8
closed_loop_controller.kp_yaw: 1.5
closed_loop_controller.max_vx: 0.75
closed_loop_controller.max_vy: 0.35
closed_loop_controller.max_vyaw: 1.0
closed_loop_controller.finish_dist: 0.15
```

**`time_forward = 0.8` 秒**是 SCAN 的“蓝球”逻辑：取轨迹上 0.8 秒后的点，而非固定距离。

---

## 移植方案

### 已确认的决策

| 项 | 决定 |
|---|---|
| **控制器** | **用 SCAN 的 `closed_loop_controller`** |
| 点云 | ✅ `/cloud_registered_body` 直接 remap |
| 模式 | `navi_mode=3`（参考路径） |

### 完整架构

```text
【你】FAST-LIO → 定位 → TF
                ↓
     ┌─ 适配层（需写）──────────┐
     │ TF map→body → /body_pose    │
     │ TF map→livox → /sensor_pose │
     └──────────────┬─────────────┘
                    ↓
【你】A* → /planned_path → remap → /initial_path
                    ↓
【SCAN】plan_env + path_searching + bspline_opt
                    ↓ planning/bspline
【SCAN】closed_loop_controller → /cmd_vel
                    ↓
【你】go2w_cmd_bridge → Go2-W
```

**`d1_controller` 不再启动**（SCAN 接管跟踪）。

### 需要写的东西

#### 1. TF → Odometry 适配节点（唯一必须写的）

```cpp
// 输入：TF (map → body, map → livox_frame)
// 输出：/body_pose (Odometry), /sensor_pose (Odometry)
// 约 60 行
```

#### 2. 启动配置

```python
# launch
Node(
    package='scan_planner', executable='scan_planner_node',
    parameters=['planner.yaml', {
        'fsm.navi_mode': 3,
        'grid_map.cloud_is_world': False,
        'grid_map.need_extrinsic': True,
    }],
    remappings=[
        ('body_pose', '/body_pose'),
        ('sensor_pose', '/sensor_pose'),
        ('cloud', '/cloud_registered_body'),      # ← 关键
        ('initial_path', '/planned_path'),        # ← 接你的 A*
    ]
)
Node(
    package='scan_planner', executable='closed_loop_controller',
    parameters=['controllers.yaml'],
    remappings=[
        ('body_pose', '/body_pose'),
        ('cmd_vel', '/cmd_vel'),                  # 直接给桥
    ]
)
```

#### 3. 停用 d1_controller

```python
# workbench_navigation.launch.py 里移除
- Node(package='octo_planner', executable='d1_controller', ...)
```

---

## 要注意的风险

### 1. 你现有的控制改进会失效

| 现有能力 | SCAN 里 |
|---|---|
| 纯追踪 ω=v·κ | 换成 kp_yaw × yaw_error |
| 指令平滑（斜率+滤波） | ❌ 无 |
| 蓝球弧长插值 | 换 B 样条 evaluateDeBoorT(t) |
| 运行时限速 `/nav_speed_limit` | ❌ 只能改参数 |
| 定位失效停车 | 有 `fail_safe`，语义不同 |

**建议**：SCAN 的 `closed_loop_controller.cpp` 是独立节点，可以**改造它**加上你的平滑和限速。

### 2. 两套地图并存

```
你的 OctoMap（全局，静态）+ SCAN 滑动栅格（局部，实时）
```

**好处**：SCAN 不受你地图质量问题影响  
**坏处**：SCAN 会在你判禁行的地方照走不误（如果实时点云是空的）

### 3. 参数要按 Go2-W 重调

```yaml
# SCAN 默认按 Go2（纯四足）调的
max_vy: 0.35       # Go2-W 是轮腿，侧移特性不同
max_vyaw: 1.0
```

### 4. `/cmd_vel` 独占问题

SCAN 的控制器发到 `cmd_vel`（相对名）。如果 `d1_controller` 也在跑，会冲突。

**处理**：停用 `d1_controller`，或用 remap + 仲裁。

### 5. 仿真依赖缺失

`go2_description` 等 5 个包被注释掉，**`run.launch.py` 无法直接用**（它会尝试启动 `robot_state_publisher` + xacro）。

**解决**：自己写 launch，只启动需要的节点。

---

## 实施计划

```text
① 写 TF → Odometry 适配节点                    ← 半天
② 写 SCAN 启动 launch（绕过仿真依赖）          ← 2 小时
③ 接 navi_mode=3，用 /planned_path 作参考      ← 1 小时
④ 停用 d1_controller，验证 /cmd_vel 正常        ← 1 小时
⑤ 实机低速验证（0.2 m/s，开阔场地）            ← 1 天
⑥ 按 Go2-W 调参（max_vy / kp_yaw / time_forward）← 1 天
```

**总计约 2~3 天**

---

## 备选方案（如果 SCAN 不理想）

### 方案 B：只用 plan_env

```text
【SCAN】plan_env → 局部占据栅格
            ↓
【你】A*（数据源叠加动态层）→ 路径
            ↓
【你】d1_controller（纯追踪）
```

**优点**：零冲突，复用你验证过的控制  
**缺点**：没有 B 样条平滑、没有时间前视

**工作量**：1~2 天

### 方案 C：借鉴 SCAN 的控制思想，不改代码

```cpp
// 在 d1_controller 里实现时间前视
lookahead = clamp(current_speed * time_forward (0.8s), 0.25, 0.8);
```

**工作量**：半天  
**效果**：蓝球逻辑与 SCAN 一致，但无避障

---

## 验证清单

移植后需要确认：

```text
□ scan_planner_node 启动，无报错
□ grid_map/occupancy 能看到实时障碍
□ 收到 /initial_path 后输出 planning/bspline
□ closed_loop_controller 输出 cmd_vel
□ 墙前能停下/绕开
□ 无 false positive（空旷处不误刹）
□ 点云断流时 fail_safe 生效
```
