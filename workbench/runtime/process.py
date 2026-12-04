"""进程运行时：包装 scripts/process_manager.py。

唯一对 subprocess 与端口做判断的地方。任务层与 API 层都不应直接
调用 subprocess，一律经过这里，便于统一收敛错误与日志。
"""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import time
from functools import lru_cache
from pathlib import Path
from typing import Any

_WS_ROOT = Path(__file__).resolve().parents[2]
_SCRIPTS = _WS_ROOT / "scripts"
if str(_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(_SCRIPTS))


def _wait_pid_gone(pid: int, timeout: float) -> bool:
    """等某个 pid 消失。含僵尸也算消失（会被 init 回收）。"""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return True
        except PermissionError:
            return False
        # 已退出但未回收的僵尸不算存活
        try:
            stat = Path(f"/proc/{pid}/stat").read_text()
            if stat.split(")")[-1].split()[0] == "Z":
                return True
        except (OSError, IndexError):
            return True
        time.sleep(0.05)
    return False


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

    #: 服务名 → 外部进程的命令行特征。
    #: 用户可能手动起过 lookalike 进程，或者上一次没清干净，
    #: 只认自己 spawn 的会漏掉它们，导致「结束建图」后节点仍占着设备。
    EXTERNAL_PATTERNS = {
        "livox": "livox_ros_driver2_node",
        "fastlio": "fastlio_mapping",
        "localization": "open3d_loc_node",
        "nav": "workbench_navigation.launch",
        "rosbridge": "rosbridge_websocket",
    }

    def stop(self, *names: str) -> list[str]:
        """停止指定服务，返回仍被占用的端口（字符串形式，可直接展示）。"""
        held: list[str] = []
        for name in names:
            if self._manager.get(name) is not None:
                try:
                    self._manager.stop(
                        name, expect_ports=self._declared_ports.get(name, ()))
                except Exception as exc:             # noqa: BLE001
                    held.append(f"{name}: {exc}")
            # 只管理本实例创建的进程组；同名外部节点不代表本实例拥有它。
            # 禁止按 pgrep 模糊匹配自动清理用户手动启动的服务。
        return held

    def _reap_external(self, name: str) -> int:
        """按命令行特征结束同名进程，返回清理数量。"""
        pattern = self.EXTERNAL_PATTERNS.get(name)
        if not pattern:
            return 0
        killed = 0
        try:
            out = subprocess.run(["pgrep", "-f", pattern],
                                 capture_output=True, text=True, timeout=3)
        except (OSError, subprocess.SubprocessError):
            return 0
        for token in out.stdout.split():
            if not token.isdigit():
                continue
            pid = int(token)
            if pid == os.getpid():
                continue
            # 兜底清理不追求优雅：给 0.2 秒握手，还没退就直接 KILL。
            # 这里等太久会让「结束建图」按钮卡住十几秒。
            for sig in (signal.SIGINT, signal.SIGTERM):
                try:
                    os.kill(pid, sig)
                except (ProcessLookupError, PermissionError):
                    break
                if _wait_pid_gone(pid, 0.4):
                    killed += 1
                    break
                time.sleep(0.1)
            else:
                try:
                    os.kill(pid, signal.SIGKILL)
                    _wait_pid_gone(pid, 1.0)
                    killed += 1
                except (ProcessLookupError, PermissionError):
                    pass
        return killed

    def stop_all(self) -> list[str]:
        """只停止本实例登记的服务，不收养或清理外部同名进程。"""
        names = set(self._manager.names())
        order = [name for name in ("nav", "bridge", "localization", "fastlio", "livox", "rosbridge") if name in names]
        return self.stop(*(order + sorted(names - set(order))))

    # ── 查询 ──────────────────────────────────────────────
    def running(self, name: str) -> bool:
        process = self._manager.get(name)
        return process is not None and (process.alive() or bool(process.group_members()))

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
