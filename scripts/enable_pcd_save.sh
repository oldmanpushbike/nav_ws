#!/bin/bash
# 启用 PCD 地图保存

echo "启用 PCD 保存功能..."

# 修改源码配置
sed -i 's/pcd_save_en: false/pcd_save_en: true/' \
    ~/go2w_nav_ws/src/FAST_LIO_ROS2/config/mid360_nuc_mapping.yaml

# 同步到 install 目录
sed -i 's/pcd_save_en: false/pcd_save_en: true/' \
    ~/go2w_nav_ws/install/fast_lio/share/fast_lio/config/mid360_nuc_mapping.yaml

echo "重新编译..."
cd ~/go2w_nav_ws
colcon build --packages-select fast_lio

echo ""
echo "已启用 PCD 保存！"
echo "重启 FAST-LIO 后，建图完成时按 Ctrl+C 会自动保存地图"
echo "保存位置: ~/go2w_nav_ws/maps/fastlio_YYYYMMDD_HHMMSS/scans.pcd"
