"""Robust child-process management for the workbench backend.

The previous implementation only waited for the *launch* process to exit and
then forgot the group. `ros2 launch` spawns its nodes in the same session but
shuts them down asynchronously, so ports (8081/9090) often stayed bound after a
"successful" stop and the next start failed with "Address already in use".

This module fixes that by:
  * tracking every child in its own session (process group),
  * waiting for the whole group to drain, not just the leader,
  * escalating SIGINT -> SIGTERM -> SIGKILL with configurable timeouts,
  * verifying that the expected TCP ports are actually free afterwards,
  * reporting orphans still holding a port so the UI can show them.
"""

from __future__ import annotations

import os
import signal
import socket
import subprocess
import time
from pathlib import Path


# Ports each logical service is expected to bind, used for post-stop checks.
SERVICE_PORTS: dict[str, tuple[int, ...]] = {
    'navigation': (8081, 9090),
    'web': (8081,),
    'rosbridge': (9090,),
    'workbench': (8090,),
}


class ProcessError(RuntimeError):
    pass


def port_is_free(port: int, host: str = '0.0.0.0') -> bool:
    """True when nothing is listening on `port`.

    Binds without SO_REUSEADDR on purpose: with REUSEADDR a socket lingering in
    TIME_WAIT (or a listener from a still-running process on 0.0.0.0) can make
    bind() succeed and hide a real conflict.
    """
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        try:
            sock.bind((host, port))
            return True
        except OSError:
            return False


def wait_port_free(port: int, timeout: float, host: str = '0.0.0.0') -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if port_is_free(port, host):
            return True
        time.sleep(0.1)
    return port_is_free(port, host)


def _pgid_of(pid: int) -> int:
    """Process group id of `pid`, or -1 when unavailable."""
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().split(')')[-1].split()
        return int(fields[2])       # after comm: state ppid pgrp ...
    except (OSError, IndexError, ValueError):
        return -1


def pids_listening_on(port: int) -> list[int]:
    """Best-effort list of PIDs listening on `port` (uses `ss`)."""
    try:
        out = subprocess.run(
            ['ss', '-ltnpH', f'sport = :{port}'],
            capture_output=True, text=True, timeout=2)
    except (OSError, subprocess.SubprocessError):
        return []
    pids: list[int] = []
    for line in out.stdout.splitlines():
        # ss prints users:(("python3",pid=1234,fd=3),...)
        for chunk in line.split('pid=')[1:]:
            digits = ''
            for ch in chunk:
                if ch.isdigit():
                    digits += ch
                else:
                    break
            if digits:
                pids.append(int(digits))
    return pids


class ManagedProcess:
    """A child process tracked together with its process group."""

    def __init__(self, name: str, args: list[str], cwd: Path, log_path: Path):
        self.name = name
        self.args = args
        self.log_path = log_path
        log_path.parent.mkdir(parents=True, exist_ok=True)
        log = log_path.open('w')
        try:
            self.proc = subprocess.Popen(
                args, cwd=str(cwd), stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True,   # own session => own process group
            )
        finally:
            log.close()
        self.pgid = self.proc.pid

    # ------------------------------------------------------------------ state
    def alive(self) -> bool:
        return self.proc.poll() is None

    def returncode(self):
        return self.proc.poll()

    def group_members(self) -> list[int]:
        """PIDs still alive in this process group (excluding zombies/reaped)."""
        try:
            out = subprocess.run(
                ['ps', '-eo', 'pid=,pgid=,stat='],
                capture_output=True, text=True, timeout=2)
        except (OSError, subprocess.SubprocessError):
            return []
        pids = []
        for line in out.stdout.splitlines():
            parts = line.split()
            if len(parts) < 3:
                continue
            try:
                pid, pgid = int(parts[0]), int(parts[1])
            except ValueError:
                continue
            if pgid != self.pgid or pid == os.getpid():
                continue
            # Ignore zombies: they are already dead, just not reaped.
            if parts[2].startswith('Z'):
                continue
            pids.append(pid)
        return pids

    # ------------------------------------------------------------------- stop
    def signal_group(self, sig: int) -> None:
        try:
            os.killpg(self.pgid, sig)
        except ProcessLookupError:
            pass

    def stop(self, grace: float = 20.0, term_grace: float = 10.0) -> None:
        """Stop the whole group: SIGINT -> SIGTERM -> SIGKILL."""
        # Reap a leader that already exited so it does not linger as a zombie.
        if not self.alive():
            try:
                self.proc.wait(timeout=0.1)
            except subprocess.TimeoutExpired:
                pass
        if not self.alive() and not self.group_members():
            return

        self.signal_group(signal.SIGINT)
        if self._wait_group_gone(grace):
            return

        self.signal_group(signal.SIGTERM)
        if self._wait_group_gone(term_grace):
            return

        self.signal_group(signal.SIGKILL)
        if not self._wait_group_gone(5.0):
            raise ProcessError(
                f'{self.name} 无法终止（pgid={self.pgid}）；'
                f'请手动执行: kill -9 -{self.pgid}')

    def _wait_group_gone(self, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            # Always try to reap the leader first: an unreaped zombie still
            # shows up in `ps` and would look like a live group member.
            try:
                self.proc.wait(timeout=0.2)
            except subprocess.TimeoutExpired:
                pass
            if not self.group_members():
                return True
            time.sleep(0.15)
        try:
            self.proc.wait(timeout=0.5)
        except subprocess.TimeoutExpired:
            pass
        return not self.group_members()


class ProcessManager:
    """Registry of managed children with port awareness."""

    def __init__(self, cwd: Path, log_dir: Path):
        self.cwd = cwd
        self.log_dir = log_dir
        self._procs: dict[str, ManagedProcess] = {}

    # ---------------------------------------------------------------- queries
    def get(self, name: str) -> ManagedProcess | None:
        return self._procs.get(name)

    def names(self) -> list[str]:
        return list(self._procs)

    def status(self) -> dict[str, dict]:
        return {
            name: {'pid': proc.proc.pid, 'returncode': proc.returncode()}
            for name, proc in self._procs.items()
        }

    # ----------------------------------------------------------------- spawn
    def spawn(self, name: str, args: list[str]) -> ManagedProcess:
        existing = self._procs.get(name)
        if existing and (existing.alive() or existing.group_members()):
            raise ProcessError(f'{name} 已在运行，请先停止')
        self._procs.pop(name, None)
        proc = ManagedProcess(name, args, self.cwd, self.log_dir / f'{name}.log')
        self._procs[name] = proc
        return proc

    # ------------------------------------------------------------------ stop
    def stop(self, name: str, *, expect_ports: tuple[int, ...] = (),
             port_timeout: float = 8.0) -> dict:
        """Stop one service and verify its ports were released.

        Returns a small report dict; raises ProcessError when the group could
        not be terminated or a port is still held by someone else.
        """
        proc = self._procs.get(name)
        default_ports = SERVICE_PORTS.get(name, ())
        ports = tuple(dict.fromkeys((*expect_ports, *default_ports)))

        if proc is not None:
            proc.stop()
            # 退出失败时保留管理句柄，允许再次停止并观测残留进程组。
            self._procs.pop(name, None)

        report = {'name': name, 'ports': {}}
        problems = []
        for port in ports:
            free = wait_port_free(port, timeout=port_timeout)
            report['ports'][port] = free
            if not free:
                holders = pids_listening_on(port)
                report[f'port_{port}_holders'] = holders
                problems.append(f'端口 {port} 仍被占用（pid: {holders or "未知"}）')
        if problems:
            raise ProcessError(
                f'{name} 已停止，但 ' + '；'.join(problems) +
                '。可用 sudo lsof -i :<port> 进一步排查')
        return report

    def stop_all(self, order: list[str] | None = None) -> list[dict]:
        """Stop every tracked child, collecting errors instead of aborting."""
        names = order or list(self._procs)
        # Anything not listed explicitly still gets stopped at the end.
        names += [n for n in self._procs if n not in names]
        reports = []
        errors = []
        for name in names:
            if name not in self._procs:
                continue
            try:
                reports.append(self.stop(name))
            except ProcessError as exc:
                errors.append(str(exc))
        if errors:
            raise ProcessError('；'.join(errors))
        return reports

    def adopt_orphans(self, names: list[str]) -> list[str]:
        """Report untracked processes that look like ours (by cmdline).

        Skips our own pid and any tracked child, plus the workbench server
        itself (its cmdline contains 'workbench').
        """
        found: list[str] = []
        # A tracked child runs in its own session, so *everything* it spawns
        # shares its process group id. Compare by pgid: otherwise the real
        # nodes ("fastlio_mapping", "open3d_loc_node", ...) look like orphans
        # even though they are children of a process we started ourselves.
        tracked_pgids = {p.pgid for p in self._procs.values()}
        tracked = {p.proc.pid for p in self._procs.values()}
        self_pid = os.getpid()
        # Walk up the parent chain so neither the workbench nor its launcher
        # (bash / setsid) is ever reported as an orphan.
        ancestors = {self_pid}
        pid = self_pid
        for _ in range(6):
            try:
                ppid = int(Path(f'/proc/{pid}/stat').read_text().split(')')[1].split()[1])
            except (OSError, IndexError, ValueError):
                break
            if ppid <= 1 or ppid in ancestors:
                break
            ancestors.add(ppid)
            pid = ppid
        for pattern in names:
            try:
                out = subprocess.run(
                    ['pgrep', '-af', pattern], capture_output=True, text=True, timeout=2)
            except (OSError, subprocess.SubprocessError):
                continue
            for line in out.stdout.splitlines():
                if 'pgrep' in line or '/proc/' in line:
                    continue
                pid = line.split(' ', 1)[0]
                if not pid.isdigit():
                    continue
                value = int(pid)
                if value in ancestors or value in tracked:
                    continue
                if _pgid_of(value) in tracked_pgids:
                    continue      # child of a service we started
                found.append(f'{pattern}:{pid}')
        return found
