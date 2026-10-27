#!/bin/bash
# Build the ROS2 (Jazzy) workspace for PermitNav / go2w_nav_ws.
#
# This script:
#   1. Sources the conda environment (ros2jazzy)
#   2. Sets CMAKE_PREFIX_PATH so colcon can find:
#        - ros-jazzy-* packages (conda-forge/robostack-jazzy)
#        - unitree_sdk2 (installed locally)
#   3. Runs livox_ros_driver2/build.sh jazzy
#      (this script also calls colcon build for the whole workspace)
#
# Usage:
#   bash ~/go2w_nav_ws/scripts/build_workspace.sh

set -e

WS="${GO2W_NAV_WS:-$HOME/go2w_nav_ws}"
SDK2_PATH="$WS/third_party/unitree_sdk2/install"

echo "============================================================"
echo "  Building PermitNav / go2w_nav_ws for ROS2 Jazzy (conda)"
echo "  Workspace: $WS"
echo "============================================================"

source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate ros2jazzy

# Make sure colcon and ROS tooling are visible
which colcon ros2

# Export unitree_sdk2 install path so colcon can find it
export CMAKE_PREFIX_PATH="$SDK2_PATH:$CMAKE_PREFIX_PATH"
export AMENT_PREFIX_PATH="$SDK2_PATH:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="$SDK2_PATH/lib:$LD_LIBRARY_PATH"

# Forward CMake policy workaround (Livox-SDK2's vendored cmake requires < 3.5)
export CMAKE_POLICY_VERSION_MINIMUM=3.5

cd "$WS/src/livox_ros_driver2"

if [ ! -x "./build.sh" ]; then
  chmod +x ./build.sh
fi

# livox_ros_driver2/build.sh deletes ../../install/ and runs
# colcon build --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy
./build.sh jazzy

echo "============================================================"
echo "  Build finished. To use the workspace:"
echo "    source $WS/install/setup.bash"
echo "============================================================"