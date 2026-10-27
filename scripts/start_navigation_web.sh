#!/usr/bin/env bash
# Standalone paired-map Web launcher. Does not start sensors/localization.
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ $# -lt 1 ]]; then
  echo "用法: bash scripts/start_navigation_web.sh BUNDLE [--live] [--bind 本机IP] [--bridge 网卡]"
  echo "默认离线 domain 74、本机访问；--live 使用 ROS_DOMAIN_ID（默认30），需先启动配套定位。"
  echo "--bridge 仅在 --live 下允许，始终默认禁止运动。局域网 ROS 端口没有认证，只能在可信隔离网络使用。"
  exit 2
fi
BUNDLE="$1"; shift
LIVE=false; BIND=127.0.0.1; IFACE=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --live) LIVE=true; shift;;
    --bind) BIND="${2:?缺少监听地址}"; shift 2;;
    --bridge) IFACE="${2:?缺少网卡}"; shift 2;;
    *) echo "未知选项: $1"; exit 2;;
  esac
done
BUNDLE="$(realpath "$BUNDLE")"
python3 - "$BUNDLE" "$BIND" <<'PY'
import pathlib,json,hashlib,socket,sys
p=pathlib.Path(sys.argv[1]); m=json.loads((p/'bundle.json').read_text())
source=p/m['localization_pcd']; nav=p/m['navigation_package']
for name in ['meta.yaml','layers.npz','octomap_msg.npz']:
    if not (nav/name).is_file(): raise SystemExit('缺少地图文件: '+str(nav/name))
if hashlib.sha256(source.read_bytes()).hexdigest()!=m['localization_sha256']:
    raise SystemExit('定位 PCD SHA256 不一致，拒绝启动')
for port in [8081,9090]:
    with socket.socket() as s:
        try: s.bind((sys.argv[2],port))
        except OSError as e: raise SystemExit(f'监听地址/端口 {port} 不可用: {e}')
PY
if ! $LIVE && [[ -n "$IFACE" ]]; then echo '离线模式不能启动机器人桥'; exit 2; fi
if [[ -n "$IFACE" ]] && ! ip link show "$IFACE" >/dev/null 2>&1; then echo "网卡不存在: $IFACE"; exit 2; fi
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
ros2 pkg prefix rosbridge_server >/dev/null
export LD_LIBRARY_PATH="$WS/third_party/unitree_sdk2/install/lib:${LD_LIBRARY_PATH:-}"
if $LIVE; then export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"; else export ROS_DOMAIN_ID=74; fi
RADIUS=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["robot_radius"])' "$BUNDLE/bundle.json")
NAV=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["navigation_package"])' "$BUNDLE/bundle.json")
PIDS=()
cleanup() {
  trap - EXIT INT TERM
  for pid in "${PIDS[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
  for pid in "${PIDS[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
printf 'ROS_DOMAIN_ID=%s\n网页 http://%s:8081/\n通信 ws://%s:9090\n' "$ROS_DOMAIN_ID" "$BIND" "$BIND"
echo "定位必须使用: $BUNDLE/localization.pcd；本脚本不启动雷达或定位。"
if [[ "$BIND" != 127.0.0.1 ]]; then echo '警告：ROS 控制接口无认证，请仅在隔离可信网络使用，并限制防火墙来源。'; fi
if [[ -n "$IFACE" ]]; then
  echo '启动指令桥：默认禁用。不要用自主执行按钮给手动控制解锁。'
  ros2 run go2w_cmd_bridge go2w_cmd_bridge --ros-args -p network_interface:="$IFACE" -p start_enabled:=false -p cmd_timeout:=0.5 -p send_stopmove_on_disable:=true &
  PIDS+=("$!")
fi
ros2 launch "$WS/scripts/workbench_navigation.launch.py" package_path:="$BUNDLE/$NAV" radius:="$RADIUS" launch_web:=true web_bind:="$BIND" rosbridge_bind:="$BIND" &
PIDS+=("$!")
wait -n "${PIDS[@]}"
