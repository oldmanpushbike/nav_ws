"""可取消的地图处理进程组；不触碰 ROS 进程。"""
from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import threading
from pathlib import Path


class ProcessingJobs:
    def __init__(self):
        self._lock = threading.Lock()
        self._process = None
        self._cancelled = False

    def run(self, maps_root, action, data):
        with self._lock:
            if self._process is not None:
                return {"ok": False, "error": "已有地图处理任务正在运行"}
            self._cancelled = False
            proc = subprocess.Popen(
                [sys.executable, "-m", "workbench.runtime.processing", str(maps_root), action],
                cwd=Path(__file__).resolve().parents[2],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                text=True, start_new_session=True,
            )
            self._process = proc
        try:
            stdout, stderr = proc.communicate(json.dumps(data), timeout=1200)
            with self._lock:
                cancelled = self._cancelled
            if cancelled:
                return {"ok": False, "error": "本次处理已中止，已完成阶段保留"}
            if proc.returncode:
                return {"ok": False, "error": "处理失败：" + stderr[-1000:]}
            # 算法可能打印诊断信息，协议结果使用独立前缀。
            result = next(line[7:] for line in reversed(stdout.splitlines())
                          if line.startswith("RESULT:"))
            return json.loads(result)
        except subprocess.TimeoutExpired:
            self.cancel()
            proc.communicate()
            return {"ok": False, "error": "处理超时，任务已终止"}
        except (ValueError, StopIteration, OSError) as exc:
            self.cancel()
            return {"ok": False, "error": "处理任务未完成：" + str(exc)}
        finally:
            with self._lock:
                self._process = None

    def cancel(self):
        with self._lock:
            proc = self._process
            if proc is None:
                return
            self._cancelled = True
            try:
                os.killpg(proc.pid, signal.SIGTERM)
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(timeout=3)
            except ProcessLookupError:
                pass
            # 主进程退出不代表它的算法子进程已退出。
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


def main():
    from workbench.main import build_api
    api = build_api(maps_root=Path(sys.argv[1]), start_ros=False)
    response = api.dispatch(sys.argv[2], json.load(sys.stdin))
    print("RESULT:" + json.dumps(response.payload), flush=True)


if __name__ == "__main__":
    main()
