# 04 · 定位

> **当前默认后端已切换为 Open3D C++ 多尺度 ICP（见 [13-open3d-localization.md](13-open3d-localization.md)）。**
> 本文记录原 Python 实现（`FAST_LIO_LOCALIZATION2`）的逻辑，工作台仍可回退使用。

## 定位链路

```
Livox MID360
    ↓ /livox/lidar + /livox/imu
FAST-LIO (fastlio_mapping)
    ↓ /Odometry              (camera_init 系下的相对运动)
    ↓ /cloud_registered      (配准后点云，camera_init 系)
    ↓ /cloud_registered_body (机体系点云，body 系)
    ↓
FAST_LIO_LOCALIZATION2
    每 2 秒做一次 ICP：
      当前扫描(去畸变) ↔ 旧地图(localization.pcd)
    ↓ /map_to_odom           (map→camera_init 修正)
    ↓ /workbench/localization_status (JSON: fitness/RMSE/accepted)
    ↓
transform_fusion
    ↓ TF: map → camera_init → body → base_link
```

**核心机制**：FAST-LIO 负责**相对运动**，ICP 负责**绝对位置修正**。

---

## ICP 定位细节

### 算法（`global_localization.py`）

```python
def global_localization(self, pose_estimation):
    # ① 传感器新鲜度检查（2 秒无数据 → 降级）
    # ② 用当前位姿裁地图 FOV
    map_fov = self.crop_global_map_in_FOV(pose_estimation)
    # ③ 粗配准（scale=5，对应距离 1.25 m，40 次迭代）
    coarse = self.registration_at_scale(scan, map_fov, pose_estimation, scale=5)
    # ④ 精配准（scale=1，对应距离 0.25 m，100 次迭代）
    fine = self.registration_at_scale(scan, map_fov, coarse.transformation, scale=1)
    # ⑤ 用细图重测残差（避免粗体素量化误差）
    # ⑥ 门限判断
    accepted = (fitness > 0.8 and rmse <= 0.20 and correspondences >= 100
                and translation_jump <= 0.5 and angle_jump <= 10°)
```

### 接受门限

| 参数 | 值 | 说明 |
|---|---:|---|
| `localization_threshold` | 0.8 | fitness（对应点比例） |
| `max_inlier_rmse` | 0.20 m | 残差均方根 |
| `min_correspondences` | 100 | 最少对应点数 |
| `max_correction_translation` | 0.5 m | 单次修正平移上限 |
| `max_correction_angle_deg` | 10° | 单次修正角度上限 |

**注意**：`fitness` 是“能找到对应点的比例”，**不是位置正确的概率**。高分也可能匹配到错误的相似区域。

### 距离参数

| 参数 | 值 | 含义 |
|---|---:|---|
| 粗配准对应距离 | 1.25 m | scale=5 × 0.25 |
| 精配准对应距离 | 0.25 m | `correspondence_distance` |
| 地图体素 | 0.4 m | `map_voxel_size` |
| 扫描体素 | 0.1 m | `scan_voxel_size` |
| 定位频率 | 0.5 Hz | `freq_localization` |

---

## 失效可恢复机制

### 问题背景

**旧逻辑**（会永久失效）：

```python
if tracking_failures >= 3 or 传感器中断 or 点数不足:
    self.initialized = False      # 永久退出，不再做 ICP
```

**后果**：
- 一旦失效，`fitness` 永远是 0.000；
- 手工初始位姿入口已禁用；
- **只能重启整个导航栈**。

### 新逻辑（可恢复）

```python
# 传感器中断 / 点数不足
self.tracking_degraded = True      # 仅标记降级，保持 initialized

# ICP 成功
self.consecutive_rejects = 0
self.last_good_localization = now
if self.tracking_degraded:
    log.info("Localization recovered.")    # ← 自动恢复

# ICP 失败
self.consecutive_rejects += 1
self.tracking_degraded = True
if now - self.last_good_localization > recover_timeout (10s):
    self.initialized = False       # 才真正放弃
```

**效果**：机器人离开墙边、LIO 恢复出点后，**ICP 能自动重新收敛**，不必重启。

### 新增参数

```yaml
recover_timeout: 10.0    # 持续失败多少秒才放弃
```

---

## 跨楼层为什么必飘（重要）

### 四个结构性缺陷

#### 缺陷 1：ICP 裁图用自身位姿（自证循环）

```python
def crop_global_map_in_FOV(self, pose_estimation):
    T_map_to_base = pose_estimation @ T_odom_to_base
    # 只保留前方 FOV 内的地图点
```

**用错误位姿裁图 → 裁出错误区域 → 在错误区域里找匹配 → 无法发现错误。**

楼梯上时，裁出的是“上一层的天花板 + 这一层的地面”混合区，ICP 收敛到物理上错误的位姿。

#### 缺陷 2：单层平面假设

整条链路的假设：

| 环节 | 假设 |
|---|---|
| 找平 | 单一参考平面 → z=0 |
| 高度图 `floor_z` | 逐列取最低占据 |
| 导航层裁剪 | `floor_z ± 1.5 m` |
| 禁行判定 | 相对局部地面高度 |

**二楼地板在 z=3 m，被当成“高于地面的障碍”，几何上与一楼不可区分。**

#### 缺陷 3：楼梯感知混叠

```
    ┌─┐        ┌─┐       ← 每级台阶长得一样
  ┌─┤ ├─┐   ┌─┤ ├─┐
──┴─┴─┴─┴───┴─┴─┴─┴──
```

ICP 会把第 3 级台阶点匹配到第 5 级——**几何上完全一样**。

**实测证据**：

```
fine: 0.927 → 0.911 → 0.884 → 0.868 → 0.826 → 0.691 → 0.313 → 0.062 → 0.000
      （7 秒内渐进崩溃）
```

#### 缺陷 4：FAST-LIO 楼梯丢点

```yaml
blind: 0.5              # 楼梯近景大量点被丢
point_filter_num: 3     # 再削 2/3
filter_size_surf: 0.5
```

**实测日志**：

```
1794119130 → 连续 5 次 "No point, skip this scan!"
```

跳帧 = 无观测约束 = 纯 IMU 推算 = 必然漂。

### 根治方案：Elevator-LIO

| 改进 | 解决 |
|---|---|
| 多楼层地图（每层独立） | 缺陷 2 |
| 楼层切换检测 | 缺陷 3 |
| 垂直方向专门处理 | 缺陷 4 |
| 楼梯口/电梯门锚点 | 缺陷 1 |

**参考**：`github.com/xiaofan4122/Elevator-LIO`（FAST-LIO2 的多楼层扩展）

**代价**：ROS 1 → ROS 2 适配 + 建图流程重做 + 导航层按楼层拆分。

---

## 诊断方法

### 查看定位状态

```bash
# 实时状态（JSON）
ros2 topic echo /workbench/localization_status --once

# 期望
{"accepted": true, "fitness": 0.951, "rmse": 0.156, "correspondences": 1234, ...}
```

### 健康判据

| 指标 | 健康 | 警告 | 危险 |
|---|---:|---:|---:|
| fitness | > 0.90 | 0.80~0.90 | < 0.80 |
| RMSE | < 0.16 m | 0.16~0.20 | > 0.20 |
| 连续拒绝 | 0 | 1~2 | ≥ 3 |

### 查看 LIO 是否跳帧

```bash
grep -c "No point, skip this scan" ~/.ros/log/fastlio_mapping_*.log
```

**持续出现 → LIO 有问题**，定位会随之漂移。

### 人工确认定位是否真的对

**不要只看 fitness**。在工作台或 8081 网页：

1. 检查粉色实时扫描（`/cur_scan_in_map`）是否与地图墙、门框对齐；
2. 检查机器人位置标记是否在真实位置；
3. 移动机器人，确认标记跟着动。

---

## 自动重定位（实验，默认关闭）

**文件**：`src/FAST_LIO_LOCALIZATION2/fast_lio_localization/automatic_relocalization.py`

**流程**：

```text
聚合 8 帧点云
    ↓
重力对齐（IMU 给 roll/pitch）
    ↓
yaw 扫描（粗 15° → 细 3°）
    ↓
粗 ICP + 精 ICP
    ↓
门限：fitness≥0.8, rmse≤0.12, 对应点≥100, 倾角≤20°
    ↓
三次独立搜索一致
    ↓
接受
```

**状态**：默认关闭（`automatic_initialization=false`），**未完成实机验收**。

**已知问题**：
- 单帧几何不足，需要多帧聚合；
- 重复结构场景可能误匹配；
- 搜索耗时约 5~20 秒。

---

## 决策记录

| 决策 | 理由 | 日期 |
|---|---|---|
| 手工初始位姿保留 | 上游原项目依赖此流程 | 2026-11 |
| 门限加 RMSE 检查 | fitness 单独不够，需残差约束 | 2026-11 |
| 失败 3 次不永久退出 | 单次抖动不应导致必须重启 | 2026-11-13 |
| 自动重定位默认关闭 | 未实机验证，误匹配风险高 | 2026-11 |
