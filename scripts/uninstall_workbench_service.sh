#!/bin/bash
# 卸载工作台 systemd 服务，并恢复成可以手动启动的状态。
set -u
UNIT="$HOME/.config/systemd/user/go2w-workbench.service"

systemctl --user disable --now go2w-workbench 2>/dev/null || true
systemctl --user reset-failed go2w-workbench 2>/dev/null || true
rm -f "$UNIT"
systemctl --user daemon-reload 2>/dev/null || true

# 兜底：清掉可能残留的进程，释放 8091
pkill -f 'workbench.main' 2>/dev/null || true
for _ in 1 2 3 4; do
  ss -ltn 2>/dev/null | grep -q ':8091' || break
  sleep 0.5
done

if ss -ltn 2>/dev/null | grep -q ':8091'; then
  echo "端口 8091 仍被占用：" >&2
  ss -ltnp 2>/dev/null | grep ':8091' >&2
  exit 1
fi
echo "已卸载。现在可以手动启动：bash scripts/start_workbench_next.sh"
