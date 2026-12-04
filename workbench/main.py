"""工作台新后端入口。

    python -m workbench.main --port 8091 --static web/workbench-next

与旧工作台（scripts/workbench_server.py，8090）互不影响，可同时运行对比。
"""

from __future__ import annotations

import argparse
import signal
import sys
import threading
from pathlib import Path

_WS_ROOT = Path(__file__).resolve().parents[1]
if str(_WS_ROOT) not in sys.path:
    sys.path.insert(0, str(_WS_ROOT))

from workbench.api.routes import Api               # noqa: E402
from workbench.api.server import WorkbenchServer   # noqa: E402
from workbench.maps.ground import GroundSampler    # noqa: E402
from workbench.maps.project import ProjectStore    # noqa: E402
from workbench.runtime.process import ProcessRuntime  # noqa: E402
from workbench.runtime.ros import RosBridge        # noqa: E402
from workbench.tasks.base import TaskContext       # noqa: E402


def build_api(*, maps_root: Path, start_ros: bool = True) -> Api:
    runtime = ProcessRuntime(workspace=_WS_ROOT)
    ros = RosBridge(autostart=start_ros)
    context = TaskContext(runtime=runtime, ros=ros)
    projects = ProjectStore(maps_root)

    sampler_cache: dict[Path, GroundSampler] = {}

    def ground_factory(pcd: Path) -> GroundSampler:
        key = Path(pcd)
        if key not in sampler_cache:
            sampler_cache[key] = GroundSampler.from_pcd(key)
        return sampler_cache[key]

    return Api(context, projects, ground_factory=ground_factory,
               allow_process=start_ros)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Go2-W 工作台后端")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8091)
    parser.add_argument("--maps", type=Path, default=_WS_ROOT / "maps")
    parser.add_argument("--static", type=Path, default=_WS_ROOT / "web/workbench-next")
    parser.add_argument("--no-ros", action="store_true",
                        help="不启动 ROS 订阅，仅用于界面调试")
    args = parser.parse_args(argv)

    api = build_api(maps_root=args.maps, start_ros=not args.no_ros)
    server = WorkbenchServer(api, static_dir=args.static,
                             host=args.host, port=args.port)

    stop = threading.Event()

    def _shutdown(signum, _frame):        # noqa: ANN001 - signal 回调签名
        print(f"\n收到信号 {signum}，正在关闭…", flush=True)
        stop.set()

    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    server.start()
    print(f"工作台后端已启动：{server.address()}", flush=True)
    print(f"  地图目录: {args.maps}", flush=True)
    print(f"  静态页面: {args.static}", flush=True)
    if args.no_ros:
        print("  ROS: 已禁用（--no-ros）", flush=True)

    try:
        while not stop.is_set():
            stop.wait(1.0)
    finally:
        # 先保留 ROS 通道请求停车及关闭托管任务，再销毁监测节点。
        # 不能只退出 HTTP，把仍在输出命令的控制器留给系统收养。
        api.lifecycle.server_closing = True
        try:
            if not api.mapping.active:
                api.lifecycle.request_shutdown()
                if api.lifecycle._thread is not None:
                    api.lifecycle._thread.join()
        except ValueError:
            pass  # 建图启动/落盘中不能走普通导航关停，下面仍收敛已托管进程。
        with api.lifecycle.command_lock:
            api.context.publish_stop()
            held = api.context.runtime.stop_all()
        server.stop()
        ros = getattr(api.context, "ros", None)
        if ros is not None:
            ros.stop()
        if held:
            print(f"端口未释放: {held}", flush=True)
        print("已关闭", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
