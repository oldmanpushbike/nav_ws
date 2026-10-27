# Go2-W + MID360 导航系统启动指南

## 1. 前置条件检查

### 1.1 网络配置
确保 NUC 已配置双 IP：
```bash
# 检查网络
ip -br addr show enp2s0
```
预期输出：
```
enp2s0  UP  192.168.123.99/24  192.168.1.50/24
```

### 1.2 测试网络连接
```bash
# 测试 Go2-W
ping -c 2 192.168.123.161

# 测试 MID360
ping -c 2 192.168.1.182
```

---

## 2. 启动顺序

### 终端 1：启动雷达驱动
```bash
cd ~/go2w_nav_ws
source install/setup.bash
export ROS_DOMAIN_ID=30

ros2 launch livox_ros_driver2 msg_MID360s_launch.py
```

### 终端 2：启动 FAST-LIO 建图
```bash
cd ~/go2w_nav_ws
source install/setup.bash
export ROS_DOMAIN_ID=30

ros2 launch fast_lio mapping.launch.py config_file:=mid360_nuc_mapping.yaml rviz:=true
```

### 终端 3：打开 RViz 可视化
```bash
cd ~/go2w_nav_ws
source install/setup.bash
export ROS_DOMAIN_ID=30

rviz2 -d ~/go2w_nav_ws/install/fast_lio/share/fast_lio/rviz/rviz.rviz
```

或者简单打开：
```bash
rviz2
```
然后手动添加显示项：
- `/cloud_registered` - 配准后的点云
- `/Odometry` - 里程计路径

---

## 3. 打开 RViz 的方法

### 方法 1：使用 FAST-LIO 自带配置
```bash
rviz2 -d ~/go2w_nav_ws/install/fast_lio/share/fast_lio/rviz/rviz.rviz
```

### 方法 2：简单打开
```bash
rviz2
```

### 方法 3：带配置和显示项
在 RViz 中添加：
- **Global Options** → Fixed Frame: `camera_init`
- **Grid** → Reference Frame: `camera_init`
- **PointCloud2** → Topic: `/cloud_registered`
- **Odometry** → Topic: `/Odometry`

---

## 4. RViz 常用配置

### 4.1 添加点云显示
1. 点击左下角 **Add**
2. 选择 **By topic**
3. 找到 `/cloud_registered` → PointCloud2
4. 设置 **Color Transformer** 为 `RGB8`
5. 设置 **Style** 为 `Points`

### 4.2 添加里程计显示
1. 点击左下角 **Add**
2. 选择 **By topic**
3. 找到 `/Odometry` → Odometry
4. 设置 **Shape** 为 `Arrow` 或 `Circle`

### 4.3 添加 TF 显示
1. 点击左下角 **Add**
2. 选择 **By display type**
3. 选择 **TF**

---

## 5. 保存地图

### 5.1 启用 PCD 保存
```bash
# 修改配置
sed -i 's/pcd_save_en: false/pcd_save_en: true/' \
  ~/go2w_nav_ws/src/FAST_LIO_ROS2/config/mid360_nuc_mapping.yaml

# 同步到 install 目录
sed -i 's/pcd_save_en: false/pcd_save_en: true/' \
  ~/go2w_nav_ws/install/fast_lio/share/fast_lio/config/mid360_nuc_mapping.yaml

# 重新编译
cd ~/go2w_nav_ws
colcon build --packages-select fast_lio
```

### 5.2 建图并保存
1. 启动雷达和 FAST-LIO
2. 推着雷达/机器人在环境中移动
3. 建图完成后，按 `Ctrl+C` **正常关闭** FAST-LIO
4. PCD 文件自动保存到：`~/go2w_nav_ws/maps/fastlio_YYYYMMDD_HHMMSS/scans.pcd`

### 5.3 查看保存的地图
```bash
# 安装查看工具
sudo apt install -y pcl-tools

# 查看地图
pcl_viewer ~/go2w_nav_ws/maps/fastlio_YYYYMMDD_HHMMSS/scans.pcd
```

---

## 6. 完整建图流程

```bash
# ========== 终端 1 ==========
# 启动雷达驱动
cd ~/go2w_nav_ws
source install/setup.bash
export ROS_DOMAIN_ID=30
ros2 launch livox_ros_driver2 msg_MID360s_launch.py

# ========== 终端 2 ==========
# 启动 FAST-LIO (启用 PCD 保存)
cd ~/go2w_nav_ws
source install/setup.bash
export ROS_DOMAIN_ID=30
ros2 launch fast_lio mapping.launch.py config_file:=mid360_nuc_mapping.yaml rviz:=true

# ========== 终端 3 ==========
# 打开 RViz (可选)
rviz2 -d ~/go2w_nav_ws/install/fast_lio/share/fast_lio/rviz/rviz.rviz
```

---

## 7. 故障排查

### 7.1 雷达话题没有数据
```bash
# 检查网络
ping 192.168.1.182

# 检查 ROS 话题
ros2 topic list | grep livox
```

### 7.2 FAST-LIO 没有输出
```bash
# 检查话题
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu

# 检查 ROS_DOMAIN_ID 是否一致
echo $ROS_DOMAIN_ID  # 应该显示 30
```

### 7.3 RViz 没有显示
1. 检查 Fixed Frame 设置为 `camera_init`
2. 检查话题是否在发布
3. 检查时间同步

---

## 8. 常用命令速查

```bash
# 环境准备
source ~/go2w_nav_ws/install/setup.bash
export ROS_DOMAIN_ID=30

# 检查话题
ros2 topic list                    # 列出所有话题
ros2 topic hz <topic>              # 查看话题频率
ros2 topic echo <topic>            # 查看话题数据

# 检查节点
ros2 node list                     # 列出所有节点
ros2 node info <node>              # 查看节点信息

# 检查 TF
ros2 run tf2_ros tf2_echo map base_link

# 杀掉所有 ROS 进程
pkill -9 -f ros
```

---

## 9. 文件位置

| 文件 | 路径 |
|------|------|
| 工作区 | `~/go2w_nav_ws` |
| 雷达驱动 | `src/livox_ros_driver2` |
| FAST-LIO | `src/FAST_LIO_ROS2` |
| 地图目录 | `maps/` |
| 启动脚本 | `scripts/` |
| 配置 | `src/FAST_LIO_ROS2/config/` |

---

## 10. 下一步

地图建好后，需要用 PC 端工具处理：
- PCD 找平
- 降噪
- 转换为 OctoMap

详见：[PC端地图处理说明](./MAP_PROCESSING.md)
