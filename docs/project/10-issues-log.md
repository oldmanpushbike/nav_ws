# 10 · 问题与解决记录

> 按时间倒序。每条记录：现象 → 诊断 → 根因 → 修复 → 验证。

---

## 2026-11-18 · SCAN-Planner 编译与运行验证

### 现象

尝试移植 SCAN-Planner 做实时避障，需先确认 ROS 2 分支能否编译。

### 诊断与解决

**问题 1：`cv_bridge.h` 找不到**

```
fatal error: cv_bridge/cv_bridge.h: No such file or directory
```

**根因**：Jazzy 中头文件改名。

**修复**：

```diff
- #include <cv_bridge/cv_bridge.h>
+ #include <cv_bridge/cv_bridge.hpp>
```

**问题 2：仿真依赖缺失**

```
Failed to find: install/go2_description/share/go2_description/package.sh
```

**根因**：`scan_planner/package.xml` 依赖 5 个仿真包，其中 `go2_description` 需要 Gazebo。

**修复**：注释掉 `exec_depend`：

```xml
<!-- go2_description, local_sensing_node, map_generator, mockamap, odom_visualization -->
```

**问题 3：编译顺序**

```
Failed to find: install/bspline_opt/share/bspline_opt/package.sh
```

**修复**：必须按依赖顺序逐个编译：

```
msgs → plan_env, path_searching → bspline_opt → traj_utils → scan_planner
```

### 验证结果

全部 6 个包编译通过。运行测试：

```
模拟 x=5 处放墙，目标设 x=8
→ 规划输出 goal: 4.38 0 0.4    （调整到墙前 0.6 m）
→ final_plan_success=1
→ 优化耗时 0.95 ms
```

**结论：避障逻辑有效。**

### 关键发现

`/cloud_registered_body` **已由 FAST-LIO 直接发布**（`laserMapping.cpp:558`，`frame_id="body"`），省掉点云坐标变换节点。

---

## 2026-11-13 · 蓝球消失与撞墙

### 现象

路径规划正确，但：
1. 蓝球（跟踪点）消失
2. 机器狗直接撞墙

### 诊断

**控制器日志**：

```
Track target in base_link: x=29.625 y=-13.072    ← 蓝球距离 30 米！
```

**规划器日志**：

```
Start set to [1.595, -3.131, 0.508]
Goal set to [30.597, -22.631, 0.600]
A* path found in 13098 states. raw=103 simplified=7    ← 103 点压成 7 点
```

### 根因（两个 bug 叠加）

**Bug 1：路径简化后直接取顶点**

```cpp
for (i = base_index; ...) {
    accumulated += 距离(prev, cur);   // 一步跨 5 m
    chosen = i;
    if (accumulated >= 0.45) break;   // 第一个顶点就超了
}
```

7 个点跨 35 米，**第一段就满足 lookahead**，蓝球落在 30 米外的端点。

**Bug 2：起点索引跳过容差点**

```cpp
while (dist(robot, base_index) < reached_tolerance) ++base_index;
// 起点距离机器人 = 0 < 0.4 → 跳到第 1 点
// 从第 1 点插值 0.45 m → 实际离机器人 5.7 m
```

### 修复

**① 新增弧长插值**：

```cpp
bool interpolateAlongPlan(int start_index, double arc_len, Point & out, int & reached_index) {
    double remaining = arc_len;
    for (i = start_index; i < n-1; ++i) {
        seg = hypot(b - a);
        if (seg >= remaining) {
            t = remaining / seg;
            out = a + (b - a) * t;    // 精确插值
            return true;
        }
        remaining -= seg;
    }
    out = 终点;
}
```

**② 起点改为最近顶点**：

```cpp
int base_index = target_index_;
double best_dist = dist(robot, base_index);
for (i = target_index_; i < size; ++i) {
    d = dist(robot, i);
    if (d <= best_dist) { best_dist = d; base_index = i; }
    if (d > best_dist + tolerance) break;
}
```

**③ 新增 `publishTrackingPointMarker(Point)`**，蓝球画在插值点。

### 验证

**单元测试 4 场景**：

```
场景1（实测失败路径 35m/7点）: 蓝球距起点 0.45 m ✅（修复前 30 m）
场景2（跨段插值）: 正确跨到第 2 段 ✅
场景3（超长 lookahead）: 正确钳制在终点 ✅
场景4（已到终点）: 返回终点 ✅
```

**端到端 ROS 测试**：

```
蓝球位置: (1.972, -3.377, 0.516)
距机器人起点: 0.450 m
✅ 通过
```

---

## 2026-11-13 · 定位失效后无法恢复

### 现象

实机测试导航，运行中定位突然失效，之后再也无法恢复，只能重启。

### 诊断

**定位日志时间线**：

```
1794119111  ICP coarse=0.980 fine=0.874     ← 良好
1794119125  ICP coarse=0.908 fine=0.826     ← 开始下滑
1794119131  ICP coarse=0.921 fine=0.691     ← 跌破 0.8
1794119133  ICP coarse=0.816 fine=0.313     ← 急剧恶化
1794119137  ICP coarse=0.535 fine=0.062
1794119139  ICP coarse=0.000 fine=0.000     ← 完全失配
之后永久 0.000
```

**LIO 日志**：

```
1794119130 → 连续 5 次 "No point, skip this scan!"
```

### 根因

**三层叠加**：

1. **LIO 跳帧**：窄走廊靠墙，`blind 0.5` + `filter 0.5` + `point_filter 3` 把点削到 0；
2. **LIO 跳帧时纯 IMU 推算**：无观测约束 → 位姿漂移；
3. **定位永久失效**：

```python
if tracking_failures >= 3:
    self.initialized = False      # 永久，不再做 ICP
```

手工初始位姿入口已禁用 → **无恢复路径**。

### 修复（第 3 层）

```python
# 传感器中断 / 点数不足
self.tracking_degraded = True      # 仅降级

# ICP 成功
self.consecutive_rejects = 0
self.last_good_localization = now
if self.tracking_degraded:
    log.info("Localization recovered.")     # ← 自动恢复

# ICP 失败
self.consecutive_rejects += 1
if now - self.last_good_localization > recover_timeout (10s):
    self.initialized = False       # 才真正放弃
```

### 未修复（第 1 层）

LIO 参数未改，需现场验证。见 [03-mapping.md](03-mapping.md) 的 LIO 参数章节。

---

## 2026-11-13 · Git 仓库损坏

### 现象

```
error: object file .git/objects/fd/b1e38... is empty
fatal: bad object HEAD
```

### 诊断

```bash
find .git/objects -type f -size 0 | wc -l
# 24
```

**24 个 Git 对象文件是 0 字节。**

### 根因

疑似磁盘写入中断（未确认）。

### 修复

```bash
# ① 备份
cp -a .git /tmp/git_backup_$(date +%s)

# ② 删除空对象
find .git/objects -type f -size 0 -delete

# ③ 找存活提交
for o in $(find .git/objects -type f | sed 's|.git/objects/||; s|/||'); do
  [ "$(git cat-file -t $o 2>/dev/null)" = "commit" ] && echo "$o"
done
# 找到 5df1abc（已推送到远程的提交）

# ④ 修复 HEAD
echo "5df1abcad498bddd12e50aa8870cfa44785e7f6a" > .git/refs/heads/main

# ⑤ 重建索引
rm -f .git/index && git reset
```

### 结果

10 个改动文件完整保留，`git fsck` 无致命错误。

---

## 2026-11 · 通行层重构（多次迭代）

### 演进过程

| 版本 | 可通行 | 禁行 | 问题 |
|---|---:|---:|---|
| 上游原版 | 4,519 | 14,075 | 走廊堵死 |
| 距离场 v1 | 18,547 | **0** | 禁行全丢 |
| 距离场 v2 | 2,817 | 6,819 | 多层 z 不一致 |
| 高度图模型 | 3,843 | 3,131 | ✅ |

### 上游原版为什么堵死走廊

两条 3D 体素判据作用于不同 z 层，同一面墙画多圈，层间留空。叠加 `radius_cells=3`（0.9 m）外扩：

**走廊窄于 2×(0.3+0.3+0.9) ≈ 3 m 就被两侧禁行带叠满。**

### 距离场 v1 的 bug

```cpp
for (auto it = octree_->begin_leafs(); ...) {
    if (octree_->isNodeOccupied(*it)) continue;   // 跳过占据
    // 遍历空体素...
}
```

**OctoMap 只存占据叶节点，free=0**，循环从未执行 → 禁行全空。

诊断方法：

```cpp
RCLCPP_INFO(get_logger(), "leaf=%d free=%d", n_leaf, n_free);
// 输出：leaf=15702 free=0    ← 问题所在
```

### 距离场 v2 的问题

禁行铺满 6 层 z，可通行只有 1 层 → 视觉和逻辑不一致。

### 最终方案：高度图

```text
① 每列取最低的"下方占据、上方为空"的空隙层 → 站立层
② Δ = 与 4 邻域最大高度差
③ Δ≤1 通行 / Δ=2 加代价 / Δ≥3 禁行
④ 可通行单层输出；禁行从站立层铺到顶部
```

---

## 2026-11 · 行走不直、频繁转向

### 现象

规划路径大致正确，但机器人左右摆动，走不出直线。

### 根因

**控制律双增益正反馈**：

```cpp
cmd.angular.z = heading_error * heading_gain (0.5)
              + target.base_y * cross_track_gain (0.3);
```

```
蓝球偏左 → heading_error 让它左转
        → 同时 base_y>0 又让它左转
        → 转过头，蓝球跑到右边
        → 右转 + base_y 又推它右转
        → 摆动
```

**加上横向平移也在修正**：`linear.y = base_y * 0.5`，三处同时修正同一个误差。

### 修复

**改用标准纯追踪**：

```cpp
κ = 2·sin(α) / L
ω = v · κ                          // 单一增益，与速度关联
linear.y = 0                       // 禁用横向平移
```

### 效果

配合高度图代价场（贴墙距离衰减）+ 转向惩罚（6.0），路径明显更直。

---

## 2026-11 · 手机无法访问工作台

### 现象序列

1. 手机打不开 → **服务只绑 127.0.0.1**
2. 改绑 0.0.0.0 后 → **403 "仅允许 localhost"**
3. 修 Host 白名单后 → **501 Unsupported method ('GET')**
4. 修 do_HEAD 时 → **所有方法消失（类结构被改坏）**

### 逐层修复

**① 绑定地址**

```python
parser.add_argument('--bind', default=os.environ.get('GO2W_WORKBENCH_BIND', '127.0.0.1'))
server = ThreadingHTTPServer((args.bind, args.port), Handler)
```

**② Host 白名单动态生成**

```python
@staticmethod
def build_allowed_hosts(bind_addr):
    hosts = {'localhost', '127.0.0.1', '::1'}
    if bind_addr in ('0.0.0.0', '::', ''):
        hosts.update(_local_ipv4_addresses())
    else:
        hosts.add(bind_addr)
    return hosts
```

**③ 补 do_HEAD / do_OPTIONS**

**④ 类结构被改坏的诊断**

```python
print(hasattr(Handler, 'do_GET'))   # False → 类定义被破坏
```

原因：我的 sed/python 脚本把 `_local_ipv4_addresses()` 插到了类定义中间，导致 `class Handler` 后面的方法变成函数内局部定义。

**修复**：把辅助函数移到类之前，重新整理类结构。

---

## 2026-11 · 大地图 rosbridge 消息丢失

### 现象

8081 网页打开后地图空白。

### 根因

rosbridge 对 >1 MB 消息分片传输，`roslib.min.js` 不重组。

### 修复

`rosbridge_decoder.js`：

```javascript
ros = new ROSLIB.Ros({
    url,
    transportOptions: { decoder: createRosbridgeDecoder() }
});
```

**限制**：最多 16 个未完成消息 / 4096 段 / 64 MiB 估算。

---

## 通用经验

### 调试方法论

1. **先取证再改代码**：用数据说话（层统计、日志时间线）
2. **一次只改一个变量**
3. **改完必须验证**：单元测试 + 端到端
4. **回退要留备份**

### 高频坑

| 坑 | 教训 |
|---|---|
| 遍历 `begin_leafs()` 找空体素 | OctoMap 只存占据叶节点 |
| 路径简化 + 纯追踪 | 稀疏路径必须插值 |
| 双增益转向 | 正反馈导致摆动 |
| 半格偏移 | 体素中心 vs 下表面差 0.15 m |
| 用 sed 改 Python 结构 | 容易破坏缩进/类结构 |
| 后台测试进程残留 | 占端口，下次启动失败 |
