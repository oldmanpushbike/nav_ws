#!/usr/bin/env bash
# 验证工作台的启动 / SIGTERM 停止 / 再次启动生命周期，确保端口不残留。
set -u

WS=/home/pc/go2w_nav_ws
PORT=8090
CYCLES=${1:-3}

port_busy() {
  ss -ltn 2>/dev/null | grep -q ":${PORT} "
}

pid_on_port() {
  ss -ltnp 2>/dev/null | grep ":${PORT} " | grep -oE 'pid=[0-9]+' | cut -d= -f2 | head -1
}

start_wb() {
  local log=$1
  setsid bash -c "
    cd $WS
    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
    export ROS_DOMAIN_ID=93
    exec python3 scripts/workbench_server.py --bind 127.0.0.1
  " > "$log" 2>&1 < /dev/null &
  disown 2>/dev/null || true
}

fail=0
for i in $(seq 1 "$CYCLES"); do
  echo "=== 第 $i 轮 ==="

  if port_busy; then
    echo "  ⚠ 启动前 8090 已被占用（pid $(pid_on_port)），强制清理"
    kill -9 "$(pid_on_port)" 2>/dev/null
    sleep 2
  fi

  start_wb "/tmp/wb_cycle_$i.log"
  for _ in $(seq 1 30); do
    port_busy && break
    sleep 0.5
  done
  if port_busy; then
    echo "  ✔ 启动成功（pid $(pid_on_port)）"
  else
    echo "  ❌ 启动失败"
    tail -5 "/tmp/wb_cycle_$i.log"
    fail=1
    continue
  fi

  pid=$(pid_on_port)
  kill -TERM "$pid" 2>/dev/null
  released=0
  for _ in $(seq 1 24); do
    if ! port_busy; then released=1; break; fi
    sleep 0.5
  done
  if [ "$released" = 1 ]; then
    echo "  ✔ SIGTERM 后 8090 已释放"
  else
    echo "  ⚠ SIGTERM 后 8090 仍被占用"
    fail=1
    kill -9 "$(pid_on_port)" 2>/dev/null
  fi
done

# 收尾
pid=$(pid_on_port)
[ -n "$pid" ] && kill -9 "$pid" 2>/dev/null
sleep 1
port_busy && { echo "最终仍占用 8090"; fail=1; } || echo "最终状态：8090 空闲"

if [ "$fail" = 0 ]; then
  echo "结果：✅ 生命周期测试通过"
else
  echo "结果：❌ 存在残留问题"
fi
exit "$fail"
