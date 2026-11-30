#!/bin/bash
# 启动新版工作台后端（8091），静态页面来自同一服务。
#   bash scripts/start_workbench_next.sh          # 带 ROS
#   NO_ROS=1 bash scripts/start_workbench_next.sh # 只起界面，前端联调用
set +u
cd "$(dirname "$0")/.."
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
if [ -z "${SKIP_ROS_SETUP:-}" ] && [ -f /opt/ros/jazzy/setup.bash ]; then
  source /opt/ros/jazzy/setup.bash
  [ -f install/setup.bash ] && source install/setup.bash
fi
ARGS=(--port "${PORT:-8091}" --host "${HOST:-0.0.0.0}")
[ "${NO_ROS:-0}" = "1" ] && ARGS+=(--no-ros)
exec python3 -m workbench.main "${ARGS[@]}"
