#!/bin/bash
# 雷达地图转换流程验证脚本

set -e

echo "=========================================="
echo "  雷达地图转换流程验证"
echo "=========================================="

# 1. 环境准备
echo -e "\n[1/6] 准备环境..."
cd ~/go2w_nav_ws
source install/setup.bash
export ROS_DOMAIN_ID=30
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"

# 2. 检查包
echo -e "\n[2/6] 检查 ROS2 包..."
echo "--- 已安装的关键包 ---"
ros2 pkg list | grep -E "fast_lio|livox|jie|octo"

# 3. 检查雷达连接
echo -e "\n[3/6] 检查雷达连接..."
if ping -c 1 -W 1 192.168.1.182 > /dev/null 2>&1; then
    echo "✓ MID360 (192.168.1.182) 可达"
else
    echo "✗ MID360 不可达"
fi

# 4. 检查启动脚本
echo -e "\n[4/6] 检查启动脚本..."
for script in start_livox.sh start_fastlio.sh start_fastlio.sh.pcd_true; do
    if [ -f ~/go2w_nav_ws/scripts/$script ]; then
        echo "✓ $script 存在"
    else
        echo "✗ $script 不存在"
    fi
done

# 5. 检查地图目录
echo -e "\n[5/6] 检查地图目录..."
ls -la ~/go2w_nav_ws/maps/localization/ 2>/dev/null || echo "localization 目录为空"
ls -la ~/go2w_nav_ws/maps/jie_maps/ 2>/dev/null || echo "jie_maps 目录为空"

# 6. 检查配置
echo -e "\n[6/6] 检查 MID360 配置..."
grep -o '"ip" : "[^"]*"' ~/go2w_nav_ws/src/livox_ros_driver2/config/MID360_config.json

echo -e "\n=========================================="
echo "  基础检查完成！"
echo "=========================================="
echo -e "\n下一步："
echo "1. 终端1: ~/go2w_nav_ws/scripts/start_livox.sh"
echo "2. 终端2: ~/go2w_nav_ws/scripts/start_fastlio.sh"
echo "3. 验证: ros2 topic hz /livox/lidar"
