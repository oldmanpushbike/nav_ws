# 运动抖动修复（第一部分：指令侧）

## 问题定位

`d1_controller` 原本是纯比例跟踪 + 死区：

- `vx = clamp(dx * linear_gain)`，无加速度限制、无滤波，目标点切换时速度阶跃；
- `lookahead_distance` 仅 0.20 m，路径点密集导致目标点每秒多次跳变，方向与速度反复阶跃；
- `linear_deadband = 0.05` 在低速时"走一下停一下"；
- 增益偏大（`linear_gain 1.0`、`heading_gain 0.8`、`cross_track 0.5`）同时叠加横向 `vy`，轮腿底盘响应生硬，形成摆动。

## 本次改动

`src/jie_3d_nav/octo_planner/src/d1_controller.cpp`：

新增参数：

| 参数 | 默认 | 作用 |
|---|---|---|
| `smooth_cmd_vel` | true | 平滑总开关，关闭即恢复原样 |
| `max_linear_accel` | 0.6 m/s² | 前进加速度上限 |
| `max_lateral_accel` | 0.4 m/s² | 横向加速度上限 |
| `max_angular_accel` | 1.5 rad/s² | 角加速度上限 |
| `cmd_filter_alpha` | 0.35 | 一阶滤波系数，越小越平滑但越迟钝 |

`publishCmd()` 现在对每个轴执行：**斜率限制（accel × dt）→ 一阶滤波**。**零速度指令绕过平滑**（`publishZeroBurst()` 与停车），因此停机响应延迟没有任何增加。

`src/jie_3d_nav/octo_planner/config/nav_params.yaml` 低速平滑起步值：`lookahead 0.45`、`max_linear 0.35`、`max_lateral 0.15`、`max_angular 0.6`、`linear_gain 0.8`、`heading_gain 0.5`、`cross_track 0.3`、死区 0.02。

## 验证

- `colcon build --packages-select octo_planner`：通过；
- 新增 `scripts/test_cmd_vel_smoothing.py`（6 项：阶跃限幅、收敛、零速直通、关闭直通、加速度上限、无超调）：通过；
- 工作台 4 项测试：通过；
- 旧 `scripts/test_workbench_navigation.py` 仍因引用已清理的旧 bundle 在读取地图处失败，与本次改动无关。

## 尚未做

- **未在机器人上验证**抖动改善、也未验证更低限速是否影响跟踪精度；
- 未做路径重采样/平滑（A* 折线仍直接跟踪）；
- 横向平移默认仍开启（`max_lateral 0.15`），如仍有摆动可设 `enable_lateral_motion: false` 只走"前进+转向"；
- 地图通行性问题（断裂、天花板/桌面误判）未处理，待跨楼层方案确定后再做。

## 调参建议顺序

1. 先确认能稳定直线走完短路径；
2. 若起步/停止仍顿挫，降 `max_linear_accel` 到 0.4；
3. 若转向摆动，降 `max_angular_accel` 到 1.0 或 `heading_gain` 到 0.4；
4. 若跟线偏差变大，把 `lookahead_distance` 加回 0.35~0.4 或提高 `linear_gain`；
5. 任何调参都要保留独立急停与低速场地约束。
