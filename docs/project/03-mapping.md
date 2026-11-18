# 03 · 建图流程

## 目录命名约定

```
maps/
├── fastlio_YYYYMMDD_HHMMSS/      # LIO 原始输出
│   └── scans.pcd                 # 原始点云（可能含漂移）
├── prepared_YYYYMMDD_HHMMSS_XXX/ # 预处理后
│   ├── localization.pcd          # 下采样 + 滤波
│   └── processing.json           # 处理参数记录
├── leveled_YYYYMMDD_HHMMSS_XXX/  # 找平后
│   ├── localization.pcd          # 地面设为 z=0
│   └── processing.json           # 找平参数（tilt/count/rmse）
└── bundle_YYYYMMDD_HHMMSS_XXX/   # 完整地图包
    ├── localization.pcd          # 定位用（完整点云）
    ├── map.bt                    # OctoMap 二进制
    ├── navigation/               # 导航层
    │   ├── layers.npz            # traversable/preblocked/risk
    │   ├── meta.yaml             # 规划器参数快照
    │   └── octomap_msg.npz       # 序列化的 OctoMap
    ├── occupied_preview.npz      # 占据体素预览
    ├── bundle.json               # 清单（含 SHA256）
    └── source_processing.json    # 源地图处理记录
```

**前缀不是质量认证**，只是处理阶段的标记。

---

## 完整建图流程

### 步骤 1：录制点云

```bash
# 启动雷达
ros2 launch livox_ros_driver2 msg_MID360s_launch.py

# 启动 FAST-LIO（保存 PCD）
ros2 run fast_lio fastlio_mapping --ros-args \
  --params-file src/FAST_LIO_ROS2/config/mid360_nuc_mapping.yaml
```

**操作要求**：

| 要求 | 原因 |
|---|---|
| 启动后静止 5~10 秒 | 等 IMU 初始化和地图初始化 |
| 低速移动 | 避免运动模糊和 LIO 退化 |
| **走闭环** | 回到起点，减少累积误差 |
| 避免急转 | 旋转过快丢点 |
| 小范围验证优先 | 先 10 平米，确认不飘再扩大 |

**中断信号**：日志出现 `No Effective Points!` 连续刷屏时，立即停下检查。

### 步骤 2：检查原始 PCD（重要）

```bash
python3 - <<'PY'
import numpy as np, open3d as o3d
p = 'maps/fastlio_XXX/scans.pcd'
pc = o3d.io.read_point_cloud(p)
a = np.asarray(pc.points)
r = np.linalg.norm(a, axis=1)
print(f'点数: {len(a):,}')
print(f'X: {a[:,0].min():.1f} .. {a[:,0].max():.1f}')
print(f'Y: {a[:,1].min():.1f} .. {a[:,1].max():.1f}')
print(f'Z: {a[:,2].min():.1f} .. {a[:,2].max():.1f}')
for lo, hi in [(0,20),(20,100),(100,1e4),(1e4,1e9)]:
    m = (r>=lo)&(r<hi)
    print(f'距离 {lo:>6.0f}~{hi:<8.0f}: {m.sum():>10,} 点 ({100*m.mean():5.1f}%)')
PY
```

**判废标准**：

| 现象 | 说明 |
|---|---|
| 范围 > 100 m | 里程计发散 |
| 点数 > 1000 万 | 异常（正常房间约 100~300 万） |
| 远处点占比 > 20% | 飞点 |

**历史案例**：`fastlio_20261101_154527` 的 PCD 有 3,480 万点，X 范围 899 km，是 LIO 发散产生的废图。

### 步骤 3：预处理

工作台 ② 区，或命令行：

```python
# 下采样 + 统计滤波
voxel = 0.05            # 5 cm
nb_neighbors = 20
std_ratio = 1.5
```

**输出**：`prepared_*/localization.pcd`

### 步骤 4：地面确认与找平

工作台 ③ 区：

1. 选中 `prepared_*/localization.pcd`，预览；
2. 点"识别地面候选"；
3. 在下拉里逐个查看，**目视确认哪个是地面**；
4. 点"确认地面并找平"。

**找平做什么**：整张点云做刚体旋转，把确认的地面平面设为 `z=0`。

**输出**：`leveled_*/localization.pcd`，同时 `processing.json` 记录：

```json
{
  "operation": "confirmed_ground_rigid_leveling",
  "ground": {
    "plane": [...],
    "tilt": 9.32,        // 倾角（度）
    "count": 5863,       // 平面点数
    "height": -0.17,
    "rmse": 0.018        // 平面拟合残差
  }
}
```

**注意**：找平只做刚体旋转，不改变形状。如果选错了平面（比如选了桌面），整张图会歪。

### 步骤 5：生成 bundle

工作台 ⑤ 区：

```
分辨率：0.3 m
半径：  0.25 m
→ 生成配套地图包
```

**内部流程**：

```text
① 复制 leveled PCD → bundle/localization.pcd（定位用，完整）
② 高度裁剪 → OctoMap（导航用，默认 1.5 m 以下）
③ 高度图模型 → 生成 traversable / preblocked / risk
④ 保存 layers.npz + meta.yaml
⑤ 计算 SHA256 写入 bundle.json
```

**日志关键行**：

```
Height map: columns=6819 top_index=5
Preprocess mask rebuilt (height-map). preblocked_cells=3131 blocked_at_rise=3
Traversable rebuilt (height-map): candidates=4260 kept=3843 min_region=4
Wall distance cost: cells=3304 max=8.00 falloff=1.80
Cost layer rebuilt: step_sources=421 step_w=2.00 total_cells=3333
```

### 步骤 6：预览验证

工作台 ⑤ 区"预览配套规划层"，切换查看：

| 层 | 颜色 | 期望 |
|---|---|---|
| 占据 | 橙 | 墙、家具 |
| 可通行 | 绿 | 连续，走廊贯通 |
| 禁行 | **红** | 只有墙，不外扩 |
| 代价 | **紫** | 贴墙渐变 + 台坎，非禁止 |

---

## LIO 参数（影响建图质量）

当前 `src/FAST_LIO_ROS2/config/mid360_nuc_mapping.yaml`：

```yaml
feature_extract_enable: false
point_filter_num: 3        # 每 3 点取 1
max_iteration: 3
filter_size_surf: 0.5
filter_size_map: 0.5
blind: 0.5                 # 0.5 m 内点全丢
scan_rate: 10
extrinsic_est_en: true     # 在线估外参
```

### 建议调整（未执行，需现场验证）

```yaml
point_filter_num: 1        # 不跳点
max_iteration: 4
filter_size_surf: 0.25
filter_size_map: 0.25
blind: 0.3                 # 允许更近的点
extrinsic_est_en: false    # 避免退化场景漂外参
```

**为什么**：窄走廊靠墙时，`blind 0.5` + `filter 0.5` + `point_filter 3` 会把点削到 0，触发 `No point, skip this scan!`，导致 LIO 跳帧漂移。

---

## 已知建图问题

### 1. 里程计发散

**症状**：PCD 范围达数百米/千米，点数量异常大。

**原因**：LIO 在退化场景（空旷、纯旋转、楼梯）丢失约束，位姿推算失控。

**处理**：该图**判废重录**，不要尝试修复。

### 2. 楼梯场景漂移

**症状**：上下楼梯时点云重影、Z 方向拉伸。

**原因**：
- 楼梯踏步等间距重复纹理 → 特征匹配歧义；
- 快速俯仰 → 运动补偿失效；
- Z 方向运动对 LIO 最难。

**处理**：目前**不支持跨楼层建图**，需 Elevator-LIO。

### 3. 地面点稀疏

**症状**：可通行层出现空洞/断裂。

**原因**：
- 统计滤波删除了地面点；
- 雷达照射角度导致地面点稀疏。

**影响**：高度图 `floor(x,y)` 算不出来 → 该列无候选。

**缓解**（未实施）：形态学闭运算补孔。

---

## 检查清单

建图完成后确认：

```text
□ PCD 范围合理（< 50 m）
□ 点数合理（100~500 万）
□ 找平后地面在 z≈0
□ bundle 生成日志无异常
□ 预览：绿色连续、红色只贴墙、紫色为渐变
□ bundle.json 里 SHA256 与 localization.pcd 匹配
```
