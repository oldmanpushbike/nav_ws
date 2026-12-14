#!/bin/bash
# 启动新版工作台后端（8091），静态页面来自同一服务。
#   bash scripts/start_workbench_next.sh          # 正常工作台，默认 SCAN
#   NO_ROS=1 bash scripts/start_workbench_next.sh # 只起界面，前端联调用
#   GO2W_SCAN_DRIVE=0 bash scripts/start_workbench_next.sh # 无实机运动的调试启动
set +u
cd "$(dirname "$0")/.."
case "${1:-}" in
  --scan-drive) GO2W_SCAN_DRIVE=1; shift ;;
  '') ;;
  *) echo "用法：$0 [--scan-drive]" >&2; exit 2 ;;
esac
if [ "$#" -ne 0 ]; then echo "用法：$0 [--scan-drive]" >&2; exit 2; fi
if [ "${NO_ROS:-0}" = "1" ]; then
  GO2W_SCAN_DRIVE=0
  unset GO2W_MOTION_INTERFACE
else
  GO2W_SCAN_DRIVE="${GO2W_SCAN_DRIVE:-1}"
fi
if [ "$GO2W_SCAN_DRIVE" = "1" ]; then
  source scripts/go2w_robot_config.sh
  GO2W_MOTION_INTERFACE="${GO2W_MOTION_INTERFACE:-$GO2W_ROBOT_INTERFACE}"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
if [ -z "${SKIP_ROS_SETUP:-}" ] && [ -f /opt/ros/jazzy/setup.bash ]; then
  source /opt/ros/jazzy/setup.bash
  [ -f install/setup.bash ] && source install/setup.bash
  if [ "${GO2W_ENABLE_SCAN_PREVIEW:-0}" = "1" ] || [ "${GO2W_SCAN_DRIVE:-0}" = "1" ]; then
    if [ ! -f SCAN-Planner/install/local_setup.bash ]; then
      echo "找不到 SCAN-Planner/install，无法启用 SCAN" >&2
      exit 1
    fi
    source SCAN-Planner/install/local_setup.bash
  fi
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
if [ -n "${GO2W_MOTION_INTERFACE:-}" ]; then
  export LD_LIBRARY_PATH="$PWD/third_party/unitree_sdk2/install/lib:${LD_LIBRARY_PATH:-}"
  ARGS+=(--motion-interface "$GO2W_MOTION_INTERFACE")
fi
[ "${GO2W_SCAN_DRIVE:-0}" = "1" ] && ARGS+=(--scan-drive)
exec python3 -m workbench.main "${ARGS[@]}"
