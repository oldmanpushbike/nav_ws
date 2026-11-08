# 通行层重写：3D 体素启发式 → 2D 障碍距离场

## 原实现的问题（实测）

最新 bundle `bundle_20261102_160504_758459`（robot_radius 0.25 m）的层统计：

```text
occupied    = 15,614
traversable =  4,519
preblocked  = 14,075      ← 可通行区的 3.1 倍
risk        =  3,402
preblocked 的 z 分布: p5 0.15 / p50 0.75 / p95 1.35 m
```

`rebuildPreblockedCells()` 用两条 3D 体素启发式：

- 条件②：下方占据（地面）且同层邻域"上方有占据"→ 禁行；
- 条件③：自身与上方不占据，但下方 z-1 不占据 → 禁行。

由于体素在 z 方向量化，"下方有地面"在不同 z 层反复成立/不成立，于是**同一面墙在多个 z 层各画一圈禁行**，层与层之间留出没有格子的间隙 —— 用户看到的"里外两层禁行、中间有缝隙"就是这个。

叠加 `preblocked_costmap_radius_cells = 3`（0.9 m）向外扩张后，窄于 `2 × (0.3 + 0.9) ≈ 2.4 m` 的走廊被两侧禁行带叠满。

条件③ 还存在方向性错误：`below1_non_occupied` 在"下方为空"时为 true，导致**地板以下**的格子也被标记。

## 新实现

1. **2D 障碍投影**：只取导航高度带（`floor_z - 0.05` ~ `floor_z + navigation_max_height`）内的占据体素，投影到 XY 栅格。天花板、桌面（高于带顶）直接不参与。
2. **两遍 chamfer 距离变换**（3-4 近似），得到每个 XY 栅格的"到最近障碍的距离（米）"。
3. **单圈禁行**：`clearance < clearance_radius` 的格子才禁行 → 每个障碍只有**一圈**禁行，不再有多层环。
4. **判定限定在导航高度带**：`isCellTraversable()` 里原先的"向下遍历到 z=0"已改为只走到 `nav_z_min_`；footprint 的 preblocked 检查也加了 `isInsideNavHeight` 限制，避免被无关低层/高层阻挡。
5. **扩张半径下调**：`preblocked_costmap_radius_cells` 3 → 1，`preblocked_costmap_weight` 2.5 → 1.0（贴墙缓冲变软，路径仍会尽量居中）。

## 参数

| 参数 | 默认 | 含义 |
|---|---|---|
| `clearance_radius` | 0.45 m | 障碍周围单圈禁行距离；走廊需宽于 2×该值 |
| `navigation_max_height` | 1.5 m | 导航高度带顶（相对地面） |
| `floor_z` | 0.0 | 地面高度（找平后为 0） |
| `enable_preblocked_heuristics` | true | false = 只保留手工禁行（诊断用） |
| `preblocked_costmap_radius_cells` | 1 | 软代价扩张格数 |
| `preblocked_costmap_weight` | 1.0 | 软代价权重 |

launch 参数：`clearance_radius:=0.45`；打包脚本：`--clearance-radius`、`--nav-height`。

## 验证

- `colcon build --packages-select octo_planner`：通过（无 warning）；
- `scripts/test_workbench.py` 4 项、`test_cmd_vel_smoothing.py` 6 项：通过；
- Python/JS 语法：通过；
- **未实机验证，也未重新生成 bundle 对比层数量**。

## 验收方法

1. 重新生成一次 bundle（用新参数），观察日志：
   ```text
   Obstacle distance field: obstacles=... grid=...x... nav_band=-0.05..1.50
   Preprocess mask rebuilt. heuristics=true clearance_radius=0.45 preblocked_cells=... external=...
   ```
2. 期望：`preblocked_cells` 从 14,075 明显下降，且**悬崖式集中在单一 z 带**（不再是 0.15~1.35 分散多层）。
3. 地图上确认：每面墙只有**一圈**红色，中间无夹层空隙。
4. 窄走廊宽度 > 0.9 m 时应保持绿色连续。
5. 规划一条窄走廊路径，确认路径不贴墙、且能通过。

## 已知限制

- `clearance_radius` 是硬阈值：走廊窄于 0.9 m 会被判不可通行（这是设计取舍，需按实车宽度调）。
- 距离场按 XY 投影，**悬空障碍**（如横梁、桌面）如果落在高度带内会投影成整片禁行；高于带顶的则忽略。桌腿等细柱会形成点状障碍，符合预期。
- 跨楼层：每层各自有 `floor_z` 视图，需为每层单独生成导航层（当前实现假定单一 ground plane）。
- 软代价（`preblocked_costmap_*`）目前仍用于可视化/风险层，主判定已改为硬阈值单圈。
