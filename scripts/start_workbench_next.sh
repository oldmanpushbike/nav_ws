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
PORT="${PORT:-8091}"

# 端口被占时给出可操作的提示，而不是抛 Python traceback
if ss -ltn 2>/dev/null | grep -q ":${PORT}\b"; then
  echo "端口 ${PORT} 已被占用：" >&2
  ss -ltnp 2>/dev/null | grep ":${PORT}\b" >&2 || true
  if systemctl --user is-active --quiet go2w-workbench 2>/dev/null; then
    echo "" >&2
    echo "是 systemd 托管的实例在跑。二选一：" >&2
    echo "  要手动启动：bash scripts/uninstall_workbench_service.sh" >&2
    echo "  继续用服务：systemctl --user restart go2w-workbench" >&2
  else
    echo "" >&2
    echo "可能上次手动启动的进程没退。执行：pkill -f workbench.main" >&2
  fi
  exit 1
fi

ARGS=(--port "${PORT}" --host "${HOST:-0.0.0.0}")
[ "${NO_ROS:-0}" = "1" ] && ARGS+=(--no-ros)
exec python3 -m workbench.main "${ARGS[@]}"
