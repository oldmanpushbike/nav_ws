"""HTTP 服务：把 Api 挂到端口上。

只负责 HTTP 细节（路径解析、JSON 编解码、静态文件、关闭），
业务全部在 Api 里。可以脱离这个文件单测 Api。
"""

from __future__ import annotations

import gzip
import ipaddress
import json
import threading
import time
import subprocess
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from .routes import Api, Response
from ..runtime.processing import ProcessingJobs

#: 允许的请求体上限。动作都是小 JSON，超过这个多半是误用。
MAX_BODY = 1 << 20


def _local_ipv4_addresses() -> set[str]:
    """本机所有非回环 IPv4，用于构建 Host 白名单。"""
    addrs: set[str] = set()
    try:
        out = subprocess.run(["ip", "-br", "-4", "addr", "show", "scope", "global"],
                             capture_output=True, text=True, timeout=2)
        for line in out.stdout.splitlines():
            for token in line.split()[2:]:
                if "/" in token:
                    addrs.add(token.split("/")[0])
    except (OSError, subprocess.SubprocessError):
        pass
    return addrs


def build_allowed_hosts(bind_addr: str) -> set[str]:
    """Host 白名单。

    绑定 127.0.0.1 时只允许本机；绑定 0.0.0.0 时把本机所有网卡地址也加进来，
    这样手机能访问但伪造 Host 的外部请求仍被拒。

    注意：Wi-Fi 重连会换 IP，不能在启动时算一次就固定。
    这里返回的是「固定部分」，网卡地址在每次请求时现查，见 HostGuard。
    """
    hosts = {"localhost", "127.0.0.1", "::1"}
    if bind_addr not in ("0.0.0.0", "::", ""):
        hosts.add(bind_addr)
    return hosts


class WorkbenchServer:
    """把 Api 跑在一个独立端口上。"""

    def __init__(self, api: Api, *, static_dir: Path | None = None,
                 host: str = "0.0.0.0", port: int = 8091,
                 trusted_network: ipaddress.IPv4Network | None = None):
        self.api = api
        self.processing = ProcessingJobs()
        if hasattr(api, "lifecycle"):
            api.lifecycle.cancel_processing = self.processing.cancel
        self.static_dir = Path(static_dir) if static_dir else None
        self.host = host
        self.port = port
        self.trusted_network = trusted_network
        # 固定部分 + 启动时的网卡快照；真正的检查见 Handler._host_allowed
        self.static_hosts = build_allowed_hosts(host)
        self.wildcard = host in ("0.0.0.0", "::", "")
        self.allowed_hosts = self.static_hosts | (
            _local_ipv4_addresses() if self.wildcard else set()
        )
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    # ── 生命周期 ──────────────────────────────────────────
    def start(self) -> None:
        handler = _make_handler(self)
        self._server = ThreadingHTTPServer((self.host, self.port), handler)
        self._server.daemon_threads = True
        self._thread = threading.Thread(target=self._server.serve_forever,
                                        name="workbench-http", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self.processing.cancel()
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        if self._thread is not None:
            self._thread.join(timeout=5.0)
            self._thread = None

    @property
    def running(self) -> bool:
        return self._server is not None

    def address(self) -> str:
        return f"http://{self.host}:{self.port}"

    # ── 请求处理 ──────────────────────────────────────────
    def handle_get(self, path: str, query: dict[str, list[str]]) -> Response:
        if path in ("/api/status", "/api/status/"):
            return self.api.status()
        if path in ("/api/projects", "/api/projects/"):
            return self.api.projects_list()
        if path.startswith("/api/projects/"):
            name = path[len("/api/projects/"):].strip("/")
            return self.api.project_detail(name)
        if path in ("/api/map.pcd", "/api/map.pcd/"):
            # 供前端 3D 视图读取静态地图，避免 385k 点走 rosbridge
            project_name = (query.get("project") or [""])[0]
            return self._serve_map_pcd(project_name)
        if path in ("/api/scan-grid", "/api/scan-grid/"):
            return self.api.scan_grid((query.get("run_id") or [""])[0],
                                      (query.get("layers") or [""])[0].split(","))
        if path in ("/api/cloud", "/api/cloud/"):
            return self.api.cloud()
        if path in ("/api/preview", "/api/preview/"):
            return self.api.preview((query.get("file") or [""])[0])
        if path in ("/api/pcd", "/api/pcd/"):
            project_name = (query.get("project") or [""])[0]
            stage = (query.get("stage") or ["auto"])[0]
            return self.api.project_pcd(project_name, stage)
        if path in ("/api/layers", "/api/layers/"):
            project_name = (query.get("project") or [""])[0]
            return self.api.layers(project_name)
        if path in ("/api/poses", "/api/poses/"):
            project = (query.get("project") or [""])[0]
            return self.api.poses_list(project)
        return Response(404, {"ok": False, "error": f"未知路径: {path}"})

    def handle_post(self, path: str, body: bytes) -> Response:
        if path not in ("/api/action", "/api/action/"):
            return Response(404, {"ok": False, "error": f"未知路径: {path}"})
        if len(body) > MAX_BODY:
            return Response(400, {"ok": False, "error": "请求体过大"})
        try:
            data = json.loads(body or b"{}")
        except json.JSONDecodeError as exc:
            return Response(400, {"ok": False, "error": f"JSON 解析失败: {exc}"})
        if not isinstance(data, dict):
            return Response(400, {"ok": False, "error": "请求体应为 JSON 对象"})
        action = str(data.get("action", "")).strip()
        if not action:
            return Response(400, {"ok": False, "error": "缺少 action"})
        if action == "abort_processing":
            self.processing.cancel()
            return Response.ok(message="处理已中止，已完成阶段保留")
        if action in ("process", "ground_propose", "level", "package"):
            result = self.processing.run(self.api.projects.maps_root, action, data)
            return Response(200 if result.get("ok") else 400, result)
        return self.api.dispatch(action, data)


    def _serve_map_pcd(self, project_name: str) -> Response:
        try:
            project = self.api.projects.get(project_name)
        except KeyError:
            return Response.missing("项目")
        pcd = project.localization_pcd()
        if pcd is None or not pcd.is_file():
            return Response.missing("地图文件")
        return Response.file(pcd)


def _content_type(path: Path) -> str:
    return {
        ".html": "text/html; charset=utf-8",
        ".css": "text/css; charset=utf-8",
        ".js": "text/javascript; charset=utf-8",
        ".json": "application/json; charset=utf-8",
        ".svg": "image/svg+xml",
        ".png": "image/png",
        ".ico": "image/x-icon",
    }.get(path.suffix.lower(), "application/octet-stream")


def _make_handler(server: WorkbenchServer):
    class Handler(BaseHTTPRequestHandler):
        server_version = "Go2WWorkbench/1.0"

        def log_message(self, fmt, *args):     # noqa: A003 - 基类签名
            return                              # 静默，避免刷屏

        def _host_allowed(self) -> bool:
            """来源 Host 必须在白名单内，挡住伪造 Host 的跨站请求。

            9090 的 rosbridge 没有认证，这里多一层能少一类误访问。

            本机网卡地址每次现查：Wi-Fi 重连换 IP 后，固定白名单会失效，
            表现为「手机突然 403」。每次都查一遍代价很小。
            """
            parsed = urlparse("http://" + (self.headers.get("Host") or ""))
            host = parsed.hostname
            if not host:
                return False
            if host in server.static_hosts:
                return True
            if server.wildcard and host in _local_ipv4_addresses():
                return True
            return False

        def _peer_allowed(self) -> bool:
            if server.trusted_network is None or ipaddress.ip_address(self.client_address[0]) in server.trusted_network:
                return True
            self.close_connection = True
            if self.command == "HEAD":
                self.send_response(403)
                self.send_header("Content-Length", "0")
                self.end_headers()
            else:
                self._send(Response(403, {"ok": False, "error": "请从同一可信热点访问工作台"}))
            return False

        def _reject_host(self) -> None:
            host = urlparse("http://" + (self.headers.get("Host") or "")).hostname
            self._send(Response(403, {
                "ok": False,
                "error": f"拒绝访问：{host} 不在允许列表；"
                         "请用启动时打印的局域网地址访问",
            }))

        def _send(self, response: Response) -> None:
            body = response.body()
            preview = urlparse(self.path).path.rstrip("/") == "/api/preview"
            # Browsers normally advertise plain `gzip`. An explicit quality
            # can be omitted here; uncompressed is always a valid fallback.
            accept = self.headers.get("Accept-Encoding", "").lower().split(",")
            compressed = preview and len(body) >= 32768 and "gzip" in [part.strip() for part in accept]
            if compressed:
                body = gzip.compress(body, compresslevel=3)
            self.send_response(response.status)
            self.send_header("Content-Type", response.content_type)
            if preview:
                self.send_header("Vary", "Accept-Encoding")
            if compressed:
                self.send_header("Content-Encoding", "gzip")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _static(self, path: str) -> bool:
            root = server.static_dir
            if root is None:
                return False
            relative = "index.html" if path in ("/", "") else path.lstrip("/")
            candidate = (root / relative).resolve()
            try:
                candidate.relative_to(root.resolve())
            except ValueError:
                return False                # 路径穿越
            if not candidate.is_file():
                return False
            payload = candidate.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", _content_type(candidate))
            self.send_header("Content-Length", str(len(payload)))
            # 前端改动频繁，一律不缓存；版本号只用于区分构建
            self.send_header("Cache-Control", "no-store, must-revalidate")
            self.send_header("Pragma", "no-cache")
            self.send_header("Expires", "0")
            self.end_headers()
            self.wfile.write(payload)
            return True

        def do_HEAD(self):                  # noqa: N802 - 基类命名
            """HEAD 只回响应头，便于排查缓存与类型问题。"""
            if not self._host_allowed():
                return self._reject_host()
            if not self._peer_allowed():
                return
            parsed = urlparse(self.path)
            path = parsed.path
            if path.startswith("/api/"):
                response = server.handle_get(path, parse_qs(parsed.query))
            else:
                relative = "index.html" if path in ("/", "") else path.lstrip("/")
                root = server.static_dir
                candidate = (root / relative).resolve() if root else None
                if (candidate and candidate.is_relative_to(root.resolve())
                        and candidate.is_file()):
                    response = Response.file(candidate, _content_type(candidate))
                else:
                    response = Response(404, {"ok": False, "error": "未找到"})
            body = response.body()
            self.send_response(response.status)
            self.send_header("Content-Type", response.content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store, must-revalidate")
            self.end_headers()

        def do_GET(self):                   # noqa: N802 - 基类命名
            if not self._host_allowed():
                return self._reject_host()
            if not self._peer_allowed():
                return
            parsed = urlparse(self.path)
            path = parsed.path
            if path.startswith("/api/"):
                self._send(server.handle_get(path, parse_qs(parsed.query)))
                return
            if not self._static(path):
                self._send(Response(404, {"ok": False, "error": "未找到"}))

        def do_POST(self):                  # noqa: N802
            if not self._host_allowed():
                return self._reject_host()
            if not self._peer_allowed():
                return
            # Host 白名单不等于 CSRF 防护：浏览器跨站请求也会带合法 Host。
            origin = self.headers.get("Origin")
            if origin and origin not in (
                    "http://" + self.headers.get("Host", ""),
                    "https://" + self.headers.get("Host", "")):
                self.close_connection = True
                return self._send(Response(403, {"ok": False, "error": "拒绝跨站操作"}))
            if self.headers.get("Sec-Fetch-Site") == "cross-site":
                self.close_connection = True
                return self._send(Response(403, {"ok": False, "error": "拒绝跨站操作"}))
            parsed = urlparse(self.path)
            try:
                length = int(self.headers.get("Content-Length") or 0)
            except ValueError:
                length = -1
            if length < 0 or length > MAX_BODY or self.headers.get("Transfer-Encoding"):
                self.close_connection = True
                return self._send(Response(400, {"ok": False, "error": "无效的请求体长度"}))
            body = self.rfile.read(length) if length else b""
            self._send(server.handle_post(parsed.path, body))

    return Handler


def serve(api: Api, *, static_dir: Path | None = None,
          host: str = "0.0.0.0", port: int = 8091) -> WorkbenchServer:
    server = WorkbenchServer(api, static_dir=static_dir, host=host, port=port)
    server.start()
    return server
