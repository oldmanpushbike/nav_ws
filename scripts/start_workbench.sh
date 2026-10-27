#!/usr/bin/env bash
set -e
WS="${GO2W_NAV_WS:-$(cd "$(dirname "$0")/.." && pwd)}"
if [ -f /opt/ros/jazzy/setup.bash ]; then
  source /opt/ros/jazzy/setup.bash
elif ! command -v ros2 >/dev/null; then
  echo '请先 source ROS2 的 setup.bash' >&2
  exit 1
fi
source "$WS/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
export LD_LIBRARY_PATH="$WS/third_party/unitree_sdk2/install/lib:${LD_LIBRARY_PATH:-}"
exec python3 "$WS/scripts/workbench_server.py" "$@"
