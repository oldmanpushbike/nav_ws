#!/bin/bash
# 快速启动建图流程

echo "=========================================="
echo "  启动建图系统"
echo "=========================================="

cd ~/go2w_nav_ws
source install/setup.bash
export ROS_DOMAIN_ID=30

# 检查网络
echo "检查网络..."
if ping -c 1 192.168.1.182 > /dev/null 2>&1; then
    echo "✓ MID360 连接正常"
else
    echo "✗ MID360 连接失败"
fi

# 启动雷达
echo "启动雷达驱动..."
gnome-terminal -- bash -c "ros2 launch livox_ros_driver2 msg_MID360s_launch.py; exec bash" &

sleep 3

# 启动 FAST-LIO
echo "启动 FAST-LIO..."
gnome-terminal -- bash -c "ros2 launch fast_lio mapping.launch.py config_file:=mid360_nuc_mapping.yaml rviz:=true; exec bash" &

sleep 2

# 打开 RViz
echo "打开 RViz..."
sleep 5
rviz2 -d ~/go2w_nav_ws/install/fast_lio/share/fast_lio/rviz/rviz.rviz &

echo ""
echo "=========================================="
echo "  建图系统已启动！"
echo "=========================================="
echo ""
echo "提示："
echo "1. 建图完成后按 Ctrl+C 正常关闭"
echo "2. 如需保存地图，先启用 PCD 保存功能"
echo ""
