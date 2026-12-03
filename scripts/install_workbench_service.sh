#!/bin/bash
# 把工作台装成 systemd user 服务。默认**不开机自启**。
#   bash scripts/install_workbench_service.sh           安装并立即启动
#   bash scripts/install_workbench_service.sh --enable  同时设为开机自启
set -eu
cd "$(dirname "$0")/.."

UNIT_DIR="$HOME/.config/systemd/user"
mkdir -p "$UNIT_DIR"
install -m 644 scripts/workbench-next.service "$UNIT_DIR/go2w-workbench.service"
systemctl --user daemon-reload

# 先释放端口，避免新旧实例打架
bash scripts/stop_workbench_next.sh || true

systemctl --user start go2w-workbench
if [ "${1:-}" = "--enable" ]; then
  systemctl --user enable go2w-workbench
  echo "已启用开机自启。这会让服务常驻，手动启动前需先 stop。"
else
  echo "未启用开机自启（关机后不会自动起来）。要开自启加 --enable。"
fi
systemctl --user --no-pager status go2w-workbench | head -8
