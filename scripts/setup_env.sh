#!/bin/bash
# Source this file to set up the PermitNav / go2w_nav_ws environment
# in your current shell:
#
#   source ~/go2w_nav_ws/scripts/setup_env.sh
#
# After sourcing, ros2, colcon, and the workspace's built packages
# are on PATH. ROS_DOMAIN_ID defaults to 30 to match the launch
# scripts in this workspace.

CONDA_ENV="${CONDA_ENV:-ros2jazzy}"

source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate "$CONDA_ENV"

WS="${GO2W_NAV_WS:-$HOME/go2w_nav_ws}"
SDK2="$WS/third_party/unitree_sdk2/install"

if [ -f "$WS/install/setup.bash" ]; then
  source "$WS/install/setup.bash"
fi

# Conda envs do NOT automatically put $CONDA_PREFIX/lib on LD_LIBRARY_PATH
# (only some vendored subdirs). robostack-stacks ROS2 nodes link against
# librclcpp.so, libnav_msgs__rosidl_typesupport_cpp.so, etc. which live in
# $CONDA_PREFIX/lib, so we must add it explicitly.
CONDA_LIB="$CONDA_PREFIX/lib"

# Strip any previous occurrences of these paths to avoid duplication, then
# prepend so conda's libs win over system libs of the same SONAME.
clean_path() {
  local needle="$1"
  local cleaned=""
  local IFS=':'
  for p in $LD_LIBRARY_PATH; do
    [ "$p" = "$needle" ] && continue
    cleaned="${cleaned:+${cleaned}:}${p}"
  done
  LD_LIBRARY_PATH="$cleaned"
}
clean_path "$CONDA_LIB"
clean_path "$SDK2/lib"

export LD_LIBRARY_PATH="$CONDA_LIB:$SDK2/lib:$LD_LIBRARY_PATH"
export CMAKE_PREFIX_PATH="$SDK2:$CONDA_PREFIX:$CMAKE_PREFIX_PATH"
export AMENT_PREFIX_PATH="$SDK2:$CONDA_PREFIX:$AMENT_PREFIX_PATH"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"

echo "============================================================"
echo "  PermitNav / go2w_nav_ws environment ready"
echo "  ROS distro : $(ros2 --help 2>/dev/null | grep -o 'ros2 [a-z]*' | head -1)"
echo "  Python     : $(python --version 2>&1)"
echo "  Workspace  : $WS"
echo "  ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "============================================================"
echo "  Quick start:"
echo "    ls ~/go2w_nav_ws/scripts"
echo "    bash ~/go2w_nav_ws/scripts/start_livox.sh"
echo "    bash ~/go2w_nav_ws/scripts/start_fastlio.sh"
echo "============================================================"