#!/bin/bash
# 停掉通过 systemd 托管的工作台后端，释放 8091。
# 手动前台启动前先跑这个，否则会报 Address already in use。
set +e
if systemctl --user is-active --quiet go2w-workbench 2>/dev/null; then
  systemctl --user stop go2w-workbench
  echo "已停止 systemd 服务 go2w-workbench"
fi
for _ in 1 2 3 4 5; do
  ss -ltn 2>/dev/null | grep -q ':8091' || break
  sleep 0.5
done
if ss -ltn 2>/dev/null | grep -q ':8091'; then
  echo "端口 8091 仍被占用：" >&2
  ss -ltnp 2>/dev/null | grep ':8091' >&2
  exit 1
fi
echo "端口 8091 已释放"
