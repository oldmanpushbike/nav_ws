# 09 · 操作命令

## 编译

### 主工作区

```bash
cd /home/pc/go2w_nav_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

colcon build --packages-select octo_planner jie_octomap go2w_cmd_bridge \
  --cmake-args -DAMENT_CMAKE_SYMLINK_INSTALL=OFF
```

**注意**：必须带 `-DAMENT_CMAKE_SYMLINK_INSTALL=OFF`，否则可能报符号链接错误。

### 单个包

```bash
colcon build --packages-select octo_planner --cmake-args -DAMENT_CMAKE_SYMLINK_INSTALL=OFF
```

### SCAN-Planner

```bash
cd /home/pc/go2w_nav_ws/SCAN-Planner
source /opt/ros/jazzy/setup.bash

# 必须按依赖顺序
colcon build --packages-select scan_planner_msgs
source install/setup.bash
colcon build --packages-select plan_env path_searching
colcon build --packages-select bspline_opt
colcon build --packages-select traj_utils
colcon build --packages-select scan_planner
```

---

## 启动

### 工作台

```bash
cd /home/pc/go2w_nav_ws
bash scripts/start_workbench.sh
```

默认：

```
ROS_DOMAIN_ID = 30
GO2W_WEB_BIND = 0.0.0.0        # 8081/9090
GO2W_WORKBENCH_BIND = 0.0.0.0  # 8090
```

**自定义绑定**：

```bash
# 只本机（最安全）
GO2W_WORKBENCH_BIND=127.0.0.1 GO2W_WEB_BIND=127.0.0.1 bash scripts/start_workbench.sh

# 只绑 Wi-Fi
GO2W_WORKBENCH_BIND=10.158.105.217 bash scripts/start_workbench.sh
```

**后台运行**：

```bash
nohup bash scripts/start_workbench.sh > /tmp/workbench.log 2>&1 &
```

### 独立导航网页（不用工作台）

```bash
bash scripts/start_navigation_web.sh maps/bundle_XXX

# 手机访问
bash scripts/start_navigation_web.sh maps/bundle_XXX --bind 10.158.105.217

# 实时模式（不自动开传感器）
bash scripts/start_navigation_web.sh maps/bundle_XXX --live
```

### 直接 launch

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=30

ros2 launch scripts/workbench_navigation.launch.py \
  package_path:=/home/pc/go2w_nav_ws/maps/bundle_XXX/navigation \
  radius:=0.25 \
  launch_web:=true \
  web_bind:=0.0.0.0 \
  rosbridge_bind:=0.0.0.0
```

**注意**：`package_path` 必须指向 `navigation` 子目录，不能是 bundle 根目录。

---

## 停止

### 正常停止（推荐）

工作台 ⑥ 区：

- **一键关闭导航软件** → 停导航+桥，保留定位
- **停止所有服务** → 全停

### 命令行停止

```bash
# 导航（保留定位）
pkill -f workbench_navigation.launch

# 定位链
pkill -f global_localization.py
pkill -f transform_fusion.py
pkill -f fastlio_mapping
pkill -f livox_ros_driver2

# 工作台
pkill -f workbench_server.py

# 全部清理
pkill -f 'workbench_navigation|workbench_server|global_localization|transform_fusion|fastlio_mapping|go2w_cmd_bridge|rosbridge_websocket|no_cache_http'
```

### 确认清理

```bash
ss -ltn | grep -E ':8080|:8081|:8090|:9090'   # 期望只有 8080
pgrep -af 'fastlio|livox|global_localization|go2w_cmd|jie_path_node|d1_controller'
```

---

## 建图

### 启动雷达 + LIO

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=30

ros2 launch livox_ros_driver2 msg_MID360s_launch.py
ros2 run fast_lio fastlio_mapping --ros-args \
  --params-file src/FAST_LIO_ROS2/config/mid360_nuc_mapping.yaml
```

### 检查数据

```bash
ros2 topic hz /livox/lidar      # 期望 ~10 Hz
ros2 topic hz /livox/imu        # 期望 ~200 Hz
ros2 topic hz /Odometry         # 期望 ~10 Hz
```

### 检查点云质量

```bash
python3 - <<'PY'
import numpy as np, open3d as o3d, glob
p = sorted(glob.glob('maps/fastlio_*/scans.pcd'))[-1]
pc = o3d.io.read_point_cloud(p); a = np.asarray(pc.points)
print(f'{p}\n  点数 {len(a):,}')
print(f'  X {a[:,0].min():.1f}..{a[:,0].max():.1f}')
print(f'  Y {a[:,1].min():.1f}..{a[:,1].max():.1f}')
print(f'  Z {a[:,2].min():.1f}..{a[:,2].max():.1f}')
PY
```

---

## 生成地图包

### 工作台

⑤ 区：选 PCD → 预览 → 设分辨率/半径 → 生成

### 命令行

```bash
cd /home/pc/go2w_nav_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash

python3 scripts/workbench_package.py \
  maps/leveled_XXX/localization.pcd \
  --resolution 0.3 \
  --radius 0.25
```

**输出**：`maps/bundle_YYYYMMDD_HHMMSS_XXX/`

### 检查生成结果

```bash
D=$(ls -td maps/bundle_* | head -1)
grep -E 'Height map|Preprocess|Traversable|Wall distance|Cost layer' \
  $D/octo_planner_jie_path_node.log | head -5
```

**期望**：

```
Height map: columns=6819 top_index=5
Preprocess mask rebuilt (height-map). preblocked_cells=3131 blocked_at_rise=3
Traversable rebuilt (height-map): candidates=4260 kept=3843 min_region=4
Wall distance cost: cells=3304 max=8.00 falloff=1.80
Cost layer rebuilt: step_sources=421 step_w=2.00 total_cells=3333
```

---

## Qt 地图编辑

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=74     # 独立 domain，避免和导航冲突
ros2 launch jie_octomap map_manager.launch.py
```

界面里填：

- **root**（bundle 根目录）：`/home/pc/go2w_nav_ws/maps/bundle_XXX`
- **name**（导航包名）：`navigation`

### 编辑操作

| 按键 | 作用 |
|---|---|
| `W` / `S` | 画笔移动 X |
| `A` / `D` | 画笔移动 Y |
| `Q` / `E` | 画笔移动 Z |
| `空格` | 应用当前格修改 |

编辑类型：

- `occupied` — 标记占据
- `preblocked` — 标记禁行
- `traversable` — 标记可通行
- `clear` — 清除（多层）

---

## 调试

### 查看话题

```bash
ros2 topic list
ros2 topic hz /cmd_vel
ros2 topic echo /planned_path --once
ros2 topic echo /tracking_point_marker --once
ros2 topic echo /workbench/localization_status --once
```

### 查看 TF

```bash
ros2 run tf2_ros tf2_echo map base_link
ros2 run tf2_ros tf2_echo map body
ros2 run tf2_ros tf2_echo camera_init body
```

### 查看节点

```bash
ros2 node list
ros2 node info /jie_path_node
ros2 node info /d1_controller
```

### 修改参数（运行时）

```bash
# 碰撞半径
ros2 param set /jie_path_node robot_radius 0.35

# 查看
ros2 param get /jie_path_node robot_radius
```

**注意**：修改 `robot_radius` 会触发规划器**自动重算三层并重新规划**。

### 查看日志

```bash
# 最新的控制器日志
tail -50 ~/.ros/log/d1_controller_*.log

# 最新的规划器日志
tail -50 ~/.ros/log/jie_path_node_*.log

# LIO 是否跳帧
grep -c "No point, skip this scan" ~/.ros/log/fastlio_mapping_*.log
```

---

## 测试

### 已实现的测试

```bash
cd /home/pc/go2w_nav_ws

# 工作台基础（4 项）
python3 scripts/test_workbench.py

# 指令平滑（6 项）
python3 scripts/test_cmd_vel_smoothing.py

# 自动重定位门限（2 项）
python3 scripts/test_automatic_relocalization.py

# Open3D 合成场景
python3 scripts/test_relocalization_open3d.py

# 导航集成（需要旧 bundle，当前会失败）
python3 scripts/test_workbench_navigation.py
```

### 语法检查

```bash
python3 -m py_compile scripts/*.py
node --input-type=module --check < web/workbench/main.js
node --input-type=module --check < src/jie_3d_nav/jie_octomap/web/main.js
bash -n scripts/*.sh
```

---

## Git

```bash
cd /home/pc/go2w_nav_ws

# 状态
git status --short
git log --oneline -5

# 提交
git add -A
git commit -m "说明"

# 推送（需解锁 SSH key）
ssh-add ~/.ssh/id_ed25519
git push origin main
```

### 仓库损坏时

```bash
# 检查
git fsck --no-progress

# 找存活提交
for o in $(find .git/objects -type f | sed 's|.git/objects/||; s|/||'); do
  [ "$(git cat-file -t $o 2>/dev/null)" = "commit" ] && echo "$o $(git log -1 --format='%s' $o)"
done

# 修复 HEAD
echo "<存活提交sha>" > .git/refs/heads/main
rm -f .git/index && git reset
```

---

## 常见故障速查

| 现象 | 命令/处理 |
|---|---|
| 端口被占用 | `ss -ltnp \| grep 8090` → `pkill -f workbench_server.py` |
| 手机打不开 | `ss -ltn \| grep 8090` 看是否 0.0.0.0 |
| 定位 fitness=0 | `grep -c "No point" ~/.ros/log/fastlio_mapping_*.log` |
| 蓝球消失 | `ros2 topic echo /tracking_point_marker --once` |
| 桥不使能 | `ros2 topic echo /go2w_cmd_enabled --once` |
| 地图不显示 | 强刷浏览器 `Ctrl+Shift+R` |
| 参数改了没生效 | 确认重启了对应节点 |
