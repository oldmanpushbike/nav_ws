#!/bin/bash
# 验证雷达数据流脚本

cd ~/go2w_nav_ws
source install/setup.bash
export ROS_DOMAIN_ID=30

echo "=========================================="
echo "  启动 Livox 雷达驱动..."
echo "=========================================="

# 后台启动 livox 驱动
ros2 launch livox_ros_driver2 msg_MID360_launch.py &

LIVO_PID=$!

echo "Livox 驱动 PID: $LIVO_PID"
echo "等待 5 秒让驱动初始化..."

sleep 5

echo -e "\n=========================================="
echo "  检查雷达话题..."
echo "=========================================="

# 检查话题
echo "--- 可用话题 (livox 相关) ---"
ros2 topic list | grep -E "livox|/points|/imu" || echo "暂无 livox 话题"

echo -e "\n--- 话题频率检查 ---"
ros2 topic hz /livox/lidar 2>&1 &
HZ_PID=$!

sleep 3

# 杀掉 hz 进程
kill $HZ_PID 2>/dev/null || true

echo -e "\n=========================================="
echo "  停止 Livox 驱动..."
echo "=========================================="
kill $LIVO_PID 2>/dev/null || true

echo "验证完成!"
