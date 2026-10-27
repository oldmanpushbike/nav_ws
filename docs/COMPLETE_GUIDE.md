# 完整项目启动教程

## 完整流程图

```
MID360 雷达
    ↓
Livox 驱动（采集数据）
    ↓
FAST-LIO（建图/里程计）
    ↓
PCD 地图保存
    ↓
PC 端处理（找平/降噪/转OctoMap）
    ↓
NUC 端导入处理后的地图
    ↓
FAST_LIO_LOCALIZATION2（全局定位）
    ↓
localization bridge（发布 TF）
    ↓
jie_3d_nav（网页端规划）
    ↓
controller（输出 /cmd_vel）
    ↓
go2w_cmd_bridge（转发到 Go2-W）
```

---

## 第 0 步：前置条件

### 0.1 网络配置
```bash
# 检查双 IP
ip -br addr show enp2s0
# 预期：192.168.123.99/24 + 192.168.1.50/24
```

### 0.2 测试连接
```bash
ping -c 2 192.168.123.161  # Go2-W
ping -c 2 192.168.1.182    # MID360
```

### 0.3 把 Go2-W 切到爬楼梯模式
用遥控器或官方 App 操作。

---

## 第一阶段：建图（首次使用）

### 1.1 启动 Livox 雷达驱动
```bash
# 终端 1
cd ~/go2w_nav_ws
source install/setup.bash
export ROS_DOMAIN_ID=30
ros2 launch livox_ros_driver2 msg_MID360s_launch.py
```
**看到 "Init lds lidar success!" 即成功**

### 1.2 启动 FAST-LIO 建图
```bash
# 终端 2
cd ~/go2w_nav_ws
source install/setup.bash
export ROS_DOMAIN_ID=30
ros2 launch fast_lio mapping.launch.py config_file:=mid360_nuc_mapping.yaml rviz:=true
```

### 1.3 启用 PCD 保存（建图前先执行）
```bash
# 终端 3
sed -i 's/pcd_save_en: false/pcd_save_en: true/' \
    ~/go2w_nav_ws/src/FAST_LIO_ROS2/config/mid360_nuc_mapping.yaml

# 同步到 install 目录
sed -i 's/pcd_save_en: false/pcd_save_en: true/' \
    ~/go2w_nav_ws/install/fast_lio/share/fast_lio/config/mid360_nuc_mapping.yaml

# 重启 FAST-LIO（终端2 Ctrl+C 后重新执行 1.2）
```

### 1.4 移动建图
- 推着雷达/机器人缓慢移动
- 观察 RViz 中点云地图在构建
- 走完所有需要建图的区域

### 1.5 保存地图
```bash
# 在终端 2 中按 Ctrl+C
# PCD 自动保存到：
# ~/go2w_nav_ws/maps/fastlio_YYYYMMDD_HHMMSS/scans.pcd
```

---

## 第二阶段：PC 端地图处理

将 `scans.pcd` 拷贝到 PC 端工作区处理。详见 [PermitNav-go2w_nav_pc_ws](https://github.com/real-lsy/PermitNav-go2w_nav_pc_ws) 项目。

PC 端处理流程：
1. 自动找平
2. 降噪
3. 生成 `big_localization_raw.pcd`
4. 转换为 jie_3d_nav 地图包
5. 导出处理后的文件

---

## 第三阶段：导入处理后的地图

### 3.1 创建目录
```bash
mkdir -p ~/go2w_nav_ws/maps/localization
mkdir -p ~/go2w_nav_ws/maps/jie_maps
```

### 3.2 拷贝文件
- 把 `big_localization_raw.pcd` 放到 `maps/localization/`
- 把 jie_3d_nav 地图包放到 `maps/jie_maps/`

### 3.3 检查路径
```bash
# 定位 PCD
cat ~/go2w_nav_ws/scripts/start_fast_lio_localization2.sh

# jie_3d_nav 地图
cat ~/go2w_nav_ws/src/jie_3d_nav/octo_planner/config/nav_params.yaml
```

---

## 第四阶段：完整启动导航

按顺序启动每个节点（每个开一个终端）：

### 4.1 启动 Livox 雷达驱动
```bash
# 终端 1
cd ~/go2w_nav_ws
source install/setup.bash
export ROS_DOMAIN_ID=30
ros2 launch livox_ros_driver2 msg_MID360s_launch.py
```

### 4.2 启动 FAST-LIO
```bash
# 终端 2
cd ~/go2w_nav_ws
source install/setup.bash
export ROS_DOMAIN_ID=30
ros2 launch fast_lio mapping.launch.py config_file:=mid360_nuc_mapping.yaml rviz:=true
```

### 4.3 启动 FAST_LIO_LOCALIZATION2
```bash
# 终端 3
cd ~/go2w_nav_ws
source install/setup.bash
export ROS_DOMAIN_ID=30
ros2 launch fast_lio_localization localization.launch.py
```

### 4.4 发布初始位姿
```bash
# 终端 4
cd ~/go2w_nav_ws
source install/setup.bash
export ROS_DOMAIN_ID=30
ros2 run go2w_sensor_tools publish_initialpose_zero
```

### 4.5 启动 localization bridge
```bash
# 终端 5
cd ~/go2w_nav_ws
source install/setup.bash
export ROS_DOMAIN_ID=30
ros2 run go2w_sensor_tools localization_to_base_link_tf
```

### 4.6 启动 jie_3d_nav（含 controller）
```bash
# 终端 6
cd ~/go2w_nav_ws
source install/setup.bash
export ROS_DOMAIN_ID=30
ros2 launch jie_octomap octo_planner.launch.py launch_controller:=true
```

### 4.7 启动 go2w_cmd_bridge
```bash
# 终端 7
cd ~/go2w_nav_ws
source install/setup.bash
export ROS_DOMAIN_ID=30
ros2 run go2w_cmd_bridge go2w_cmd_bridge --ros-args -p network_interface:=enp2s0
```

---

## 第五阶段：检查系统

### 5.1 检查话题
```bash
ros2 topic hz /livox/lidar     # 雷达
ros2 topic hz /livox/imu        # IMU
ros2 topic hz /Odometry         # 里程计
ros2 topic hz /localization     # 定位
```

### 5.2 检查 TF
```bash
ros2 run tf2_ros tf2_echo map base_link
```

### 5.3 检查节点
```bash
ros2 node list
```

### 5.4 检查 /cmd_vel
```bash
ros2 topic info /cmd_vel
```

---

## 第六阶段：网页端导航

### 6.1 打开网页
浏览器访问：`http://192.168.123.99:8080`

### 6.2 设置目标点
在地图上点击目标位置。

### 6.3 机器人开始导航
- 自动规划路径
- 输出 /cmd_vel
- Go2-W 开始移动

### 6.4 紧急停止
```bash
ros2 topic pub --once /go2w_cmd_enable std_msgs/msg/Bool "{data: false}"
```

---

## 关闭系统

```bash
# 在所有终端按 Ctrl+C
# 或者使用脚本：
~/go2w_nav_ws/scripts/stop_all.sh
```

---

## 常见问题

### Q1: 雷达话题没数据
- 检查网络 IP
- 检查 ping MID360
- 确认 ROS_DOMAIN_ID=30

### Q2: FAST-LIO 不工作
- 检查 /livox/lidar 和 /livox/imu 是否有数据
- 检查 ROS_DOMAIN_ID 是否一致

### Q3: 网页看不到机器人
- 检查 TF：`ros2 run tf2_ros tf2_echo map base_link`
- 检查 /localization 话题

### Q4: 狗不动
- 检查 /go2w_cmd_enable 状态
- 检查 Go2-W 是否在爬楼梯模式
- 检查 SDK 连接

---

## 速查表

| 步骤 | 命令 |
|------|------|
| 启动雷达 | `ros2 launch livox_ros_driver2 msg_MID360s_launch.py` |
| 启动建图 | `ros2 launch fast_lio mapping.launch.py config_file:=mid360_nuc_mapping.yaml rviz:=true` |
| 启动定位 | `ros2 launch fast_lio_localization localization.launch.py` |
| 启动导航 | `ros2 launch jie_octomap octo_planner.launch.py launch_controller:=true` |
| 启动控制 | `ros2 run go2w_cmd_bridge go2w_cmd_bridge --ros-args -p network_interface:=enp2s0` |
| 网页地址 | `http://192.168.123.99:8080` |
| 停止 | `Ctrl+C` 或 `~/go2w_nav_ws/scripts/stop_all.sh` |

