"""工作台新后端入口。

    python -m workbench.main --port 8091 --static web/workbench-next

与旧工作台（scripts/workbench_server.py，8090）互不影响，可同时运行对比。
"""

from __future__ import annotations

import argparse
import ipaddress
import json
import os
import signal
import subprocess
import sys
import threading
from pathlib import Path

_WS_ROOT = Path(__file__).resolve().parents[1]
if str(_WS_ROOT) not in sys.path:
    sys.path.insert(0, str(_WS_ROOT))

from workbench.api.routes import Api               # noqa: E402
from workbench.api.server import WorkbenchServer, _local_ipv4_addresses   # noqa: E402
from workbench.maps.ground import GroundSampler    # noqa: E402
from workbench.maps.project import ProjectStore    # noqa: E402
from workbench.runtime.process import ProcessRuntime  # noqa: E402
from workbench.runtime.ros import RosBridge        # noqa: E402
from workbench.tasks.base import TaskContext       # noqa: E402


def build_api(*, maps_root: Path, start_ros: bool = True, motion_interface: str = "",
              scan_drive: bool = False) -> Api:
    runtime = ProcessRuntime(workspace=_WS_ROOT)
    ros = RosBridge(autostart=start_ros, motion_interface=motion_interface, scan_drive=scan_drive)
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


def _motion_web_binding(host: str, interface: str) -> tuple[str, ipaddress.IPv4Network]:
    """Restrict unauthenticated motion controls to the chosen hotspot subnet."""
    loopback = ipaddress.IPv4Network("127.0.0.1/32")
    if host in ("127.0.0.1", "localhost"):
        return "127.0.0.1", loopback
    try:
        result = subprocess.run(["ip", "-j", "-4", "addr", "show", "dev", interface, "scope", "global"],
                                check=True, capture_output=True, text=True, timeout=2)
        for device in json.loads(result.stdout):
            for address in device.get("addr_info", []):
                ipv4 = ipaddress.IPv4Interface(f"{address['local']}/{address['prefixlen']}")
                if host in ("0.0.0.0", str(ipv4.ip)):
                    return str(ipv4.ip), ipv4.network
    except (OSError, subprocess.SubprocessError, ValueError, KeyError):
        pass
    if host != "0.0.0.0":
        raise ValueError(f"实机控制地址必须属于热点网卡 {interface}")
    return "127.0.0.1", loopback


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Go2-W 工作台后端")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8091)
    parser.add_argument("--maps", type=Path, default=_WS_ROOT / "maps")
    parser.add_argument("--static", type=Path, default=_WS_ROOT / "web/workbench-next")
    parser.add_argument("--no-ros", action="store_true",
                        help="不启动 ROS 订阅，仅用于界面调试")
    parser.add_argument("--motion-interface", default="",
                        help="实机运动：指定 Unitree 有线网卡")
    parser.add_argument("--scan-drive", action="store_true",
                        help="启用连续 SCAN 导航（需显式指定实机网卡）")
    args = parser.parse_args(argv)
    if args.scan_drive and not args.motion_interface:
        parser.error("连续 SCAN 导航必须指定 --motion-interface")
    trusted_network = None
    if args.motion_interface:
        from socket import if_nameindex
        if args.no_ros:
            parser.error("实机导航须开启 ROS")
        if not args.scan_drive and args.host not in ("127.0.0.1", "localhost"):
            parser.error("旧低速联调入口须指定 --host 127.0.0.1；正常 SCAN 工作台支持热点访问")
        os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
        interfaces = {name for _, name in if_nameindex()}
        if args.motion_interface == "lo" or args.motion_interface not in interfaces:
            parser.error("请指定连接机器狗的有效网卡")
        hotspot = os.environ.get("GO2W_WEB_INTERFACE", "wlp1s0")
        if hotspot == args.motion_interface or hotspot == "lo":
            parser.error("热点网卡不能是 Go2-W 有线控制网卡或回环网卡")
        try:
            args.host, trusted_network = _motion_web_binding(args.host, hotspot)
        except ValueError as exc:
            parser.error(str(exc))

    api = build_api(maps_root=args.maps, start_ros=not args.no_ros,
                    motion_interface=args.motion_interface, scan_drive=args.scan_drive)
    server = WorkbenchServer(api, static_dir=args.static,
                             host=args.host, port=args.port, trusted_network=trusted_network)

    stop = threading.Event()

    def _shutdown(signum, _frame):        # noqa: ANN001 - signal 回调签名
        print(f"\n收到信号 {signum}，正在关闭…", flush=True)
        stop.set()

    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    server.start()
    print(f"工作台后端已启动：{server.address()}", flush=True)
    if server.wildcard:
        for address in sorted(_local_ipv4_addresses()):
            print(f"  手机（同一局域网）：http://{address}:{args.port}/", flush=True)
    if trusted_network:
        print(f"  实机控制仅接受 {trusted_network} 内的访问，请使用可信热点。", flush=True)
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
