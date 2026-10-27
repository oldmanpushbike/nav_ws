# 快速参考卡片

## 🚀 快速启动

### 建图
```bash
ros2 launch livox_ros_driver2 msg_MID360s_launch.py
ros2 launch fast_lio mapping.launch.py config_file:=mid360_nuc_mapping.yaml rviz:=true
```

### 导航
```bash
ros2 launch livox_ros_driver2 msg_MID360s_launch.py
ros2 launch fast_lio mapping.launch.py config_file:=mid360_nuc_mapping.yaml rviz:=true
ros2 launch fast_lio_localization localization.launch.py
ros2 run go2w_sensor_tools publish_initialpose_zero
ros2 run go2w_sensor_tools localization_to_base_link_tf
ros2 launch jie_octomap octo_planner.launch.py launch_controller:=true
ros2 run go2w_cmd_bridge go2w_cmd_bridge --ros-args -p network_interface:=enp2s0
```

## 📊 检查命令

```bash
# 话题频率
ros2 topic hz /livox/lidar
ros2 topic hz /Odometry
ros2 topic hz /localization

# TF
ros2 run tf2_ros tf2_echo map base_link

# 节点
ros2 node list
```

## 🌐 网页

```
http://192.168.123.99:8080
```

## 🛑 停止

```bash
~/go2w_nav_ws/scripts/stop_all.sh
```

## 📁 路径

| 用途 | 路径 |
|------|------|
| 工作区 | `~/go2w_nav_ws` |
| 地图 | `~/go2w_nav_ws/maps` |
| 脚本 | `~/go2w_nav_ws/scripts` |
| 文档 | `~/go2w_nav_ws/docs` |

## 🔧 网络

| 设备 | IP |
|------|-----|
| NUC | 192.168.123.99, 192.168.1.50 |
| Go2-W | 192.168.123.161 |
| MID360 | 192.168.1.182 |

