# 12 · SCAN 接入实施记录

> 记录 2026-11-18 完成的 SCAN-Planner 接入工作。
> 状态：**链路已打通并验证，未上实机。**

---

## 一、最终架构

```
Livox → FAST-LIO → TF(map→camera_init→body→base_link)
                        ↓
              ┌─────────┴──────────┐
              ↓                    ↓
    [你] /cloud_registered_body   [新增] scan_adapter/tf_to_odometry
              ↓                    ↓ /body_pose, /sensor_pose
              │                    │
    [你] A* → /planned_path        │
              ↓                    │
    [新增] path_relay              │
              ↓ /initial_path      │
              └────────┬───────────┘
                       ↓
              [SCAN] scan_planner_node
                  · 滑动栅格建图（实时点云）
                  · 局部 A* + B样条优化
                       ↓ planning/bspline
              [SCAN] closed_loop_controller
                  · 时间前视 0.8 s
                       ↓ /cmd_vel
              [你] go2w_cmd_bridge → Go2-W
```

**注意：`d1_controller` 不再启动**，避免与 SCAN 控制器抢 `/cmd_vel`。

---

## 二、新增包：`scan_adapter`

```
src/scan_adapter/
├── package.xml
├── CMakeLists.txt
├── include/scan_adapter/tf_to_odometry_node.hpp
├── src/
│   ├── odometry_math.cpp          纯逻辑（可单测）
│   ├── tf_to_odometry_node.cpp    TF → Odometry
│   └── path_relay_node.cpp        路径中继（防丢）
├── launch/scan_integration.launch.py
├── config/
│   ├── scan_planner_go2w.yaml     规划器参数
│   └── scan_controller_go2w.yaml  控制器参数
└── test/test_odometry_math.cpp    5 项单元测试
```

### 1. TF → Odometry 适配器

**为什么需要**：SCAN 订阅 `Odometry` 话题，不读 TF。

```cpp
// 参数
map_frame     = "map"
body_frame    = "body"
sensor_frame  = "livox_frame"
publish_rate  = 50.0 Hz

// 输出
/body_pose    (Odometry, map → body)
/sensor_pose  (Odometry, map → livox_frame)
```

**单元测试**（5 项，全通过）：

- 平移/旋转/坐标系复制正确
- child_frame 由调用方指定
- 协方差对角线为正
- 不影响协方差非对角项
- 大坐标（±1000 m）正常

### 2. 路径中继（关键发现）

**问题**：SCAN 用 VOLATILE QoS 订阅 `initial_path`。如果全局规划器在 SCAN 订阅匹配前发布路径，**消息会丢失，FSM 永远停在 INIT**。

**解决**：`path_relay_node`

```cpp
// 缓存最新路径，定时重发
input_path        = /planned_path
output_path       = /initial_path
republish_period  = 1.0 s

// QoS 必须与 SCAN 一致：RELIABLE + VOLATILE
// （TRANSIENT_LOCAL 会被 SCAN 的 VOLATILE 订阅拒绝）
```

**同时**：空路径（导航停止）转发一次，让 SCAN 清状态。

### 3. 参数适配（Go2-W）

**`scan_planner_go2w.yaml` 关键差异**：

```yaml
grid_map.frame_id: map           # 与现有 TF 一致，不是 world
grid_map.cloud_is_world: false   # /cloud_registered_body 是 body 系
grid_map.need_extrinsic: true    # 需要雷达到机体外参
fsm.navi_mode: 3                 # 参考路径模式
manager.max_vel: 0.35            # 保守（上游 0.75）
```

**`scan_controller_go2w.yaml`**：

```yaml
time_forward: 0.8                # 时间前视（秒）
heading_error_threshold: 0.6     # 比上游 0.8 更早原地转
max_vx: 0.35                     # 保守
max_vy: 0.10                     # 轮腿侧移很生硬，压到极低
max_vyaw: 0.6
```

---

## 三、编译

### 主工作区

```bash
cd /home/pc/go2w_nav_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select scan_adapter --cmake-args -DAMENT_CMAKE_SYMLINK_INSTALL=OFF
```

### SCAN-Planner（必须按依赖顺序）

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

### SCAN 源码的两处改动

```diff
# src/planner/plan_env/include/plan_env/grid_map.h
- #include <cv_bridge/cv_bridge.h>
+ #include <cv_bridge/cv_bridge.hpp>

# src/planner/plan_manage/package.xml（注释 5 个仿真依赖）
<!-- go2_description, local_sensing_node, map_generator, mockamap, odom_visualization -->
```

---

## 四、启动

```bash
cd /home/pc/go2w_nav_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source SCAN-Planner/install/setup.bash     # 顺序重要：SCAN 放最后
export ROS_DOMAIN_ID=30

ros2 launch scan_adapter scan_integration.launch.py
```

**launch 参数**：

```python
map_frame       = "map"
body_frame      = "body"
sensor_frame    = "livox_frame"
cloud_topic     = "/cloud_registered_body"
reference_path  = "/planned_path"
cmd_vel_topic   = "/cmd_vel"
```

---

## 五、测试结果

### 单元测试

```bash
colcon test --packages-select scan_adapter
# 5 tests passed
```

### 端到端测试（离线，模拟点云）

**测试设置**：

```
点云：机体系，前方 5 m 一堵墙 + 两侧墙形成走廊
参考路径：map 系，从 (0,0) 到 (8,0)，穿墙
机器人：静止在 (0,0)
```

**结果**：

```
阶段1（建图 12s）: odom_ok=True
阶段2（发路径）: Reference path accepted

[rebo replan] #4
start:   0   0  0.4
goal:  3.59  0  0.563        ← 目标从 8.0 调整到墙前 3.59
final_plan_success=1
[FSM]: from REPLAN_TRAJ to EXEC_TRAJ

[closed_loop_controller]: Received trajectory 12, duration 10.971s
/cmd_vel: linear.x = 0.35 m/s, 100 Hz
```

**验证项汇总**：

| 项 | 结果 |
|---|---|
| TF → Odometry | ✅ 50 Hz |
| 路径 relay | ✅ 转发正常 |
| SCAN 局部建图 | ✅ |
| 参考路径接收 | ✅ |
| **局部避障** | ✅ 目标调整到墙前 |
| B 样条生成 | ✅ |
| 控制器跟踪 | ✅ |
| **cmd_vel 输出** | ✅ 0.35 m/s @ 100 Hz |

---

## 六、调试中遇到的问题

### 问题 1：`cv_bridge.h` 不存在

```
fatal error: cv_bridge/cv_bridge.h: No such file or directory
```

**原因**：Jazzy 中头文件改名 `cv_bridge.hpp`。

### 问题 2：仿真依赖缺失

```
Failed to find: install/go2_description/share/go2_description/package.sh
```

**原因**：`scan_planner/package.xml` 依赖 5 个仿真包，其中 `go2_description` 需 Gazebo。

**处理**：注释掉 `exec_depend`，自写 launch 绕过仿真。

### 问题 3：编译顺序

```
Failed to find: install/bspline_opt/share/bspline_opt/package.sh
```

**处理**：按 `msgs → plan_env/path_searching → bspline_opt → traj_utils → scan_planner` 顺序。

### 问题 4：FSM 卡在 INIT

**现象**：`[FSM]: state: INIT` 无限循环，日志无 `Reference path accepted`。

**排查**：

```bash
ros2 node info /scan_planner_node | sed -n '/Subscribers/,/Publishers/p'
# 确认订阅了 /initial_path
```

**根因**：路径单次发布时，SCAN 订阅可能尚未匹配（DDS 发现延迟 + VOLATILE QoS）。

**修复**：新增 `path_relay_node`，缓存并定时重发。

### 问题 5：relay QoS 不兼容

**现象**：relay 有日志，但 SCAN 收不到。

**诊断**：

```bash
ros2 topic info /initial_path -v | grep -E 'Reliability|Durability'
# Publisher: RELIABLE + TRANSIENT_LOCAL
# Subscriber: RELIABLE + VOLATILE    ← 不兼容
```

**修复**：relay 发布端改 `QoS(10).reliable()`（VOLATILE）。

### 问题 6：轨迹目标为 NaN

**现象**：

```
[rebo replan]: start: 0 0 0.4
               goal: nan nan nan
```

**根因**：点云尚未进入，局部地图为空，`collision-free point` 计算失败。

**处理**：测试改为两阶段——先喂点云建图 12 秒，再发路径。

### 问题 7：测试脚本 numpy float 崩溃

```
Assertion `PyFloat_Check(field)' failed
```

**原因**：`np.arange` 产生 `np.float64`，rosidl_py 要求 Python `float`。

**修复**：显式 `float(x)`。

### 问题 8：source 顺序导致包找不到

**现象**：`package 'scan_adapter' not found`。

**原因**：`source SCAN-Planner/install/setup.bash` 会覆盖 `AMENT_PREFIX_PATH`。

**顺序**：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash                    # 主工作区
source SCAN-Planner/install/setup.bash       # SCAN 最后
```

---

## 七、与现有系统的冲突

### 1. `/cmd_vel` 冲突（必须处理）

`d1_controller` 和 SCAN 的 `closed_loop_controller` 都发 `/cmd_vel`。

**当前处理**：不启动 `d1_controller`。

**在 `workbench_navigation.launch.py` 中**：

```python
# 移除或条件化
- Node(package='octo_planner', executable='d1_controller', ...)
```

### 2. 现有控制能力失效

| 能力 | SCAN 里 |
|---|---|
| 纯追踪 ω=v·κ | 换 kp_yaw × yaw_error |
| 指令平滑（斜率+滤波） | ❌ 无 |
| 大角度先原地转 | ⚠️ 有 `heading_error_threshold` |
| `/nav_speed_limit` 运行时限速 | ❌ 只能改参数 |
| 定位失效停车 | ⚠️ 有 `fail_safe`，语义不同 |

**建议**：改造 `closed_loop_controller.cpp` 补上平滑与限速（见 [11-roadmap.md](11-roadmap.md)）。

### 3. 两套地图并存

```
你的 OctoMap（全局静态）+ SCAN 滑动栅格（局部实时）
```

- SCAN 不受你地图质量问题影响；
- 但 SCAN 会在你判禁行处照走（如果实时点云为空）。

---

## 八、实机接入检查清单

上线前确认：

```text
□ 编译通过（scan_adapter + 6 个 SCAN 包）
□ colcon test 通过（5 项）
□ source 顺序正确
□ /cloud_registered_body 有数据
□ TF map→body 可用
□ d1_controller 未启动
□ /cmd_vel 只有一个发布者（closed_loop_controller）
□ 桥 start_enabled=false
□ 首次测试用最低速度（max_vx=0.2）
□ 开阔场地、无行人、急停可用
```

### 实机测试步骤

```text
1. 启动雷达 + LIO + 定位
2. 启动 scan_adapter scan_integration.launch.py
3. ros2 topic hz /body_pose          → 期望 50 Hz
4. ros2 topic hz /cloud_registered_body → 期望 10 Hz
5. 在工作台规划一条短路径（3~5 m）
6. ros2 topic echo /initial_path --once   → 确认 relay 收到
7. 观察 scan_planner_node 日志 → 应出现 final_plan_success=1
8. ros2 topic hz /cmd_vel           → 期望 100 Hz
9. 确认桥未使能时机器人不动
10. 授权后低速测试
```

---

## 九、工作台集成（已完成）

### 控制器模式开关

`workbench_navigation.launch.py` 新增参数：

```python
controller_mode = 'd1'    # 或 'scan'
```

- `d1`（默认）：启动内置纯追踪控制器，SCAN 相关节点全部不启动；
- `scan`：启动 `tf_to_odometry` + `path_relay` + `scan_planner_node`
  + `closed_loop_controller`，**不启动 `d1_controller`**。

### 工作台网页

⑥ 区新增控制器下拉框：

```
控制器：[内置纯追踪（默认，稳定） ▾]
        [SCAN 实时避障（实验）]
```

选择后点击"启动配套导航软件"生效。

### 验证结果

| 模式 | 启动的节点 | `/cmd_vel` 发布者 |
|---|---|---|
| `d1` | d1_controller（5 节点） | d1_controller |
| `scan` | tf_to_odometry, path_relay, scan_planner_node, closed_loop_controller（8 节点） | **closed_loop_controller（唯一）** |

**确认无 `/cmd_vel` 冲突。**

---

## 十、尚未完成

| 项 | 说明 |
|---|---|
| **实机验证** | 全部测试为离线模拟 |
| **控制器改造** | SCAN 控制器缺平滑、限速、定位保护 |
| **参数调优** | 需在真实场景调整 `max_vx`、`time_forward` 等 |
| **工作台状态显示** | 未显示当前用的是哪个控制器 |
| **SCAN 可视化** | 未接入 8081 网页显示局部栅格 |
