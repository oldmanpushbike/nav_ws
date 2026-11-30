"""进程运行时：包装 scripts/process_manager.py。

唯一对 subprocess 与端口做判断的地方。任务层与 API 层都不应直接
调用 subprocess，一律经过这里，便于统一收敛错误与日志。
"""

from __future__ import annotations

import sys
from functools import lru_cache
from pathlib import Path
from typing import Any

_WS_ROOT = Path(__file__).resolve().parents[2]
_SCRIPTS = _WS_ROOT / "scripts"
if str(_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(_SCRIPTS))


@lru_cache(maxsize=1)
def _manager_module():
    import process_manager  # noqa: PLC0415 - 延迟导入，避免测试期副作用

    return process_manager


class ProcessRuntime:
    """进程管理门面。

    - `spawn` 幂等：同名已在运行时不重复启动（由 ProcessManager 保证）
    - `stop` 返回**未释放的端口**，由调用方决定是否提示用户
    """

    def __init__(self, workspace: Path | None = None, log_dir: Path | None = None):
        self.workspace = Path(workspace or _WS_ROOT)
        module = _manager_module()
        self._manager = module.ProcessManager(
            cwd=self.workspace,
            log_dir=Path(log_dir or self.workspace / "log" / "workbench"),
        )
        self._declared_ports: dict[str, tuple[int, ...]] = {}

    # ── 生命周期 ──────────────────────────────────────────
    def spawn(self, name: str, args: list[str], *, ports: tuple[int, ...] = ()) -> None:
        self._manager.spawn(name, args)
        self._declared_ports[name] = ports

    def stop(self, *names: str) -> list[str]:
        """停止指定服务，返回仍被占用的端口（字符串形式，可直接展示）。"""
        held: list[str] = []
        for name in names:
            if not self.running(name):
                continue
            try:
                self._manager.stop(name, expect_ports=self._declared_ports.get(name, ()))
            except Exception as exc:                 # noqa: BLE001 - 停止不应因单点失败而中断
                held.append(f"{name}: {exc}")
        return held

    def stop_all(self) -> list[str]:
        return self.stop(*self._manager.names())

    # ── 查询 ──────────────────────────────────────────────
    def running(self, name: str) -> bool:
        process = self._manager.get(name)
        return process is not None and process.alive()

    def pid(self, name: str) -> int | None:
        process = self._manager.get(name)
        return process.proc.pid if process is not None and process.alive() else None

    def names(self) -> list[str]:
        return self._manager.names()

    def snapshot(self) -> dict[str, Any]:
        return {
            "processes": {
                name: {"running": self.running(name), "pid": self.pid(name)}
                for name in self.names()
            }
        }

    def ros_ready(self) -> bool:
        """ROS 侧是否已有传感器在跑。"""
        return self.running("fastlio") or self.running("livox")
