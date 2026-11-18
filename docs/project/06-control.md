# 06 · 控制器（路径跟踪）

## 控制链路

```
/planned_path (nav_msgs/Path)
      ↓
d1_controller
      ① 沿折线弧长插值 → 蓝球（前视点）
      ② 纯追踪算角速度
      ③ 斜率限制 + 一阶滤波
      ④ 大角度先原地转
      ↓
/cmd_vel (Twist)
      ↓
go2w_cmd_bridge
      ① 授权保活检查
      ② 限幅
      ③ 超时停车
      ↓
Unitree SportClient::Move()
```

---

## 蓝球（跟踪点）

### 定义

**蓝球 = 机器人沿规划路径前方 `lookahead_distance` 处的点。**

### 计算流程（每 20 Hz）

```cpp
① 从 TF 读机器人当前位姿 (x, y, yaw)
② 找 base_index = 离机器人最近的路径顶点
      （不是"跳过容差内的点"，那会在起点处跳错）
③ 沿折线累计弧长，插值到 lookahead 距离处
④ 得到 target_point，发布 /tracking_point_marker
⑤ 用 target_point 算 tracking target
```

### 关键代码

```cpp
bool interpolateAlongPlan(int start_index, double arc_len,
                          geometry_msgs::msg::Point & out, int & reached_index)
{
    double remaining = std::max(0.0, arc_len);
    for (int i = start_index; i < n - 1; ++i) {
        const auto & a = plan[i].pose.position;
        const auto & b = plan[i + 1].pose.position;
        const double seg = std::hypot(b.x - a.x, b.y - a.y);
        if (seg >= remaining && seg > 1e-6) {
            const double t = remaining / seg;
            out.x = a.x + (b.x - a.x) * t;      // ← 精确插值
            out.y = a.y + (b.y - a.y) * t;
            out.z = a.z + (b.z - a.z) * t;
            reached_index = i;
            return true;
        }
        remaining -= seg;
    }
    out = plan.back().pose.position;    // 不越过终点
    return true;
}
```

### 为什么必须插值（血泪教训）

**路径简化后 103 点 → 7 点，单段可能有数米长。**

**旧实现**（直接取顶点）：

```cpp
for (i = base_index; ...) {
    accumulated += 距离(prev, cur);     // 一步跨 5 m
    chosen = i;
    if (accumulated >= 0.45) break;     // 第一个顶点就超了
}
```

**结果**：蓝球直接落在 **30 m 外的端点** → 机器人朝错误方向走 → **撞墙**。

**修复后**：蓝球精确落在前方 0.45 m，实测验证 `距起点 0.450 m`。

---

## 纯追踪（Pure Pursuit）

### 公式

```text
α = atan2(target.base_y, target.base_x)      // 目标相对机头角
κ = 2·sin(α) / L                             // 曲率，L = lookahead
ω = v · κ                                    // 角速度与速度成正比
```

### 代码

```cpp
const double alpha = std::atan2(target.base_y, target.base_x);
const double lookahead = 0.45;                          // L
const double curvature = 2.0 * std::sin(alpha) / lookahead;
double omega = cmd_vel.linear.x * curvature;            // ω = v·κ
cmd_vel.angular.z = clamp(omega, -max_angular, max_angular);
```

### 为什么不用双增益（历史教训）

**旧实现**：

```cpp
cmd.angular.z = heading_error * heading_gain              // 0.5
              + target.base_y * cross_track_gain;         // 0.3
```

**问题**：两个增益同时修正横向误差 → **正反馈**：

```
蓝球偏左 → heading_error 让它左转
        → 同时 base_y>0 又让它左转
        → 转过头，蓝球跑到右边
        → 右转 + base_y 又推它右转
        → 左右摆动（波形路线）
```

**修复**：只保留 `ω = v·κ`，去掉 `base_y × cross_track_gain`。同时**禁用横向平移**（`linear.y = 0`）——轮腿底盘侧移更易诱发摆动。

---

## 速度控制

### 巡航与减速

```cpp
// 接近目标减速
double speed_scale = 1.0;
if (target_dist < goal_slowdown_radius) {          // 0.6 m
    speed_scale = std::max(0.35, target_dist / goal_slowdown_radius);
}
const double desired_speed = cruise_speed * speed_scale;   // 0.35 m/s

// 大转角降速（转弯优先）
const double angle_speed_factor = abs_alpha > 0.6 ? 0.45
                                 : (abs_alpha > 0.3 ? 0.7 : 1.0);
cmd.linear.x = desired_speed * angle_speed_factor;
```

### 大角度先原地转

```cpp
if (|heading_error| > turn_in_place_angle_deg (60°)) {
    // 只发角速度，vx=vy=0
    publishCmd(turning_only);
    return;
}
```

**原因**：轮腿底盘同时“前进 + 侧移 + 转身”会大幅摆动。

### 指令平滑

```cpp
// ① 斜率限制
limited = slewStep(target, current, accel * dt);
// ② 一阶滤波
out = alpha * limited + (1 - alpha) * current;
```

**参数**：

```yaml
max_linear_accel: 0.6      # m/s²
max_angular_accel: 1.5     # rad/s²
cmd_filter_alpha: 0.35     # 越小越平滑
```

**关键**：**零速指令绕过平滑**，保证停车响应无延迟。

### 运行时限速

```cpp
// 订阅 /nav_speed_limit (Float32MultiArray: [线速度, 角速度])
const double max_linear = std::min(param_max_linear, runtime_max_linear_);
const double max_angular = std::min(param_max_angular, runtime_max_angular_);
```

**只影响自主导航**，不改变手动摇杆。

---

## 定位失效保护

```cpp
bool localizationReady() const {
    if (!require_localization_valid) return true;
    const double age = now - localization_received_;
    if (age > localization_timeout (1.5s)) return false;
    if (localization_valid_) return true;
    return age > localization_grace (1.0s) ? false : true;   // 宽限
}
```

**三个检查点**：

1. 收到 `start_navigation=true` 时
2. 激活路径时
3. **每个控制周期**（跟踪中失效 → 立即停车）

---

## 参数总表

```yaml
# 跟踪
lookahead_distance: 0.45          # 蓝球前视距离
cruise_speed: 0.35                # 巡航速度
goal_slowdown_radius: 0.6         # 接近目标减速起点
turn_in_place_angle_deg: 60.0     # 超过此角度先原地转

# 限速
max_linear_speed: 0.35
max_angular_speed: 0.6

# 平滑
max_linear_accel: 0.6
max_lateral_accel: 0.4
max_angular_accel: 1.5
cmd_filter_alpha: 0.35
smooth_cmd_vel: true

# 死区
linear_deadband: 0.02
angular_deadband: 0.02

# 定位保护
require_localization_valid: true
localization_timeout: 1.5
localization_grace: 1.0
```

---

## 排查指南

### 现象：蓝球消失或跳到很远

**原因**：路径稀疏 + 未插值（已修复）。

**验证**：

```bash
# 看蓝球位置
ros2 topic echo /tracking_point_marker --once

# 看机器人位置
ros2 run tf2_ros tf2_echo map base_link

# 两者距离应约等于 lookahead_distance (0.45 m)
```

### 现象：走不出直线，左右摆

**可能原因**：

| 原因 | 检查/处理 |
|---|---|
| 旧的双增益未移除 | 确认代码里没有 `base_y * cross_track_gain` |
| `lookahead_distance` 太小 | 调到 0.5~0.6 |
| 路径本身有拐点 | 看 `/planned_path` 是否之字形 |
| 定位抖动 | 看 fitness 是否稳定 |
| 转向惩罚不足 | `turn_penalty_weight` 调大 |

### 现象：撞墙

**可能原因**：

1. **蓝球跳到远处**（已修复）；
2. **路径本身穿过禁行区**（`isCellTraversable` 与层生成不一致，已修复）；
3. **定位漂移** → 机器人以为自己在别处；
4. **地图禁行层缺失**（该处未判禁行）。

### 现象：起步时原地打转

**正常行为**：`heading_error > 60°` 时先原地转。

如果转不停：

- 检查 `heading_gain`（原地旋转用）；
- 检查定位 yaw 是否跳变。

---

## 决策记录

| 决策 | 理由 | 日期 |
|---|---|---|
| 纯追踪替代双增益 | 双增益正反馈导致摆动 | 2026-11 |
| 蓝球弧长插值 | 稀疏路径直接取顶点会跳 30 m | 2026-11-13 |
| 禁用横向平移 | 轮腿侧移易摆动 | 2026-11 |
| 零速绕过平滑 | 保证停车响应 | 2026-11 |
| 大角度先原地转 | 复合运动幅度过大 | 2026-11 |
| 起点取最近顶点 | 跳过容差点会在起点跳错 | 2026-11-13 |
