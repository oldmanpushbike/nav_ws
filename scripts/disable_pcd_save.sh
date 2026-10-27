#!/bin/bash
# 禁用 PCD 地图保存

echo "禁用 PCD 保存功能..."

sed -i 's/pcd_save_en: true/pcd_save_en: false/' \
    ~/go2w_nav_ws/src/FAST_LIO_ROS2/config/mid360_nuc_mapping.yaml

sed -i 's/pcd_save_en: true/pcd_save_en: false/' \
    ~/go2w_nav_ws/install/fast_lio/share/fast_lio/config/mid360_nuc_mapping.yaml

echo "完成！"
