#!/bin/bash
set -e

WS="${GO2W_NAV_WS:-$HOME/go2w_nav_ws}"

source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate ros2jazzy
source "$WS/install/setup.bash"

export ROS_DOMAIN_ID=30

cd "$WS"

ros2 launch octo_planner web_test.launch.py launch_controller:=true
