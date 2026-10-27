#!/bin/bash

source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate ros2jazzy
source ~/go2w_nav_ws/install/setup.bash

export ROS_DOMAIN_ID=30

echo "Starting Livox MID360 driver..."
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"

ros2 launch livox_ros_driver2 msg_MID360_launch.py
