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

# 可选：加载 SCAN-Planner 环境（实时避障）。
# SCAN 编译在 SCAN-Planner/install，与主工作区是两套 prefix，必须单独 source。
# 默认不加载：只有选了 scan 控制器才需要，避免污染普通建图/定位环境。
# 启用方式：GO2W_ENABLE_SCAN=1 bash scripts/start_workbench.sh
if [ "${GO2W_ENABLE_SCAN:-0}" = "1" ]; then
  SCAN_SETUP="$WS/SCAN-Planner/install/setup.bash"
  if [ -f "$SCAN_SETUP" ]; then
    # shellcheck disable=SC1090
    source "$SCAN_SETUP"
    echo "[workbench] 已加载 SCAN-Planner 环境: $SCAN_SETUP" >&2
  else
    echo "[workbench] ⚠ GO2W_ENABLE_SCAN=1 但未找到 $SCAN_SETUP" >&2
    echo "[workbench]   请先编译：cd SCAN-Planner && colcon build（见 docs/project/12-scan-integration.md）" >&2
  fi
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
export LD_LIBRARY_PATH="$WS/third_party/unitree_sdk2/install/lib:${LD_LIBRARY_PATH:-}"
# Bind the navigation web page and rosbridge so phones on the same LAN can reach them.
# 0.0.0.0 covers all interfaces and survives Wi-Fi IP changes. Restrict exposure with a
# firewall: rosbridge has no authentication and can publish ROS commands.
# Override with: GO2W_WEB_BIND=127.0.0.1 bash scripts/start_workbench.sh   (local only)
#           or: GO2W_WEB_BIND=10.0.0.5   bash scripts/start_workbench.sh   (one address)
export GO2W_WEB_BIND="${GO2W_WEB_BIND:-0.0.0.0}"
# 工作台（建图/定位）页面默认也只监听本机；设为 0.0.0.0 让手机能看到建图页面。
# 只影响网页访问，不改变 ROS 通信。
export GO2W_WORKBENCH_BIND="${GO2W_WORKBENCH_BIND:-0.0.0.0}"
if [ "$GO2W_WEB_BIND" != "127.0.0.1" ]; then
  LAN_IPS=$(ip -br -4 addr show scope global 2>/dev/null | awk '{print $3}' | cut -d/ -f1 | tr '\n' ' ')
  echo "[workbench] 导航网页/rosbridge 绑定: $GO2W_WEB_BIND" >&2
  [ -n "$LAN_IPS" ] && echo "[workbench] 本机可用地址: $LAN_IPS" >&2
  echo "[workbench] 建图/定位工作台: http://<上列地址>:8090/" >&2
  echo "[workbench] 手机请访问 http://<上列地址>:8081/ ，网页内 rosbridge 为 ws://<同一地址>:9090" >&2
  echo "[workbench] 注意: 9090 无认证，仅限可信局域网，建议用防火墙限制来源" >&2
fi
# 启动前检查端口占用：残留进程会让 Python 直接抛 "Address already in use"，
# 这里提前给出可执行的清理命令，而不是一串 traceback。
WB_PORT="${GO2W_WORKBENCH_PORT:-8090}"
if ss -ltn 2>/dev/null | awk -v p=":$WB_PORT" '$4 ~ p"$"' | grep -q .; then
  echo "✖ 端口 $WB_PORT 已被占用：" >&2
  ss -ltnp 2>/dev/null | awk -v p=":$WB_PORT" '$4 ~ p"$"' >&2
  echo "  请先执行：pkill -f workbench_server.py   然后重试" >&2
  exit 1
fi

exec python3 "$WS/scripts/workbench_server.py" "$@"
