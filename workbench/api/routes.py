"""API 路由：只做参数校验与分派，不含业务规则。

所有写操作走 `/api/action`，读操作走 GET。这样前端只有一种写入方式，
审计与限流也只需挂一处。

本层职责边界：
- 校验参数类型与范围（业务范围校验在任务层）
- 把任务返回值翻译成 HTTP 状态码
- 不直接碰 subprocess、rclpy、文件系统
"""

from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

from ..tasks.base import TaskResult
from ..tasks.mapping import LocalizeTask, MappingTask, SensorStack
from ..tasks.navigate import NavigateTask, SpeedLimitTask
from ..tasks.preprocess import PackageTask, PreprocessTask
from ..tasks.lifecycle import Lifecycle


@dataclass
class Response:
    status: int
    payload: dict
    #: 非空时直接作为响应体返回，用于 PCD 这类二进制内容
    binary: bytes | None = None
    content_type: str = "application/json; charset=utf-8"

    @classmethod
    def ok(cls, **payload: Any) -> Response:
        return cls(200, {"ok": True, **payload})

    @classmethod
    def bad(cls, message: str, **payload: Any) -> Response:
        return cls(400, {"ok": False, "error": message, **payload})

    @classmethod
    def missing(cls, what: str) -> Response:
        return cls(404, {"ok": False, "error": f"找不到{what}"})

    @classmethod
    def server_error(cls, message: str) -> Response:
        return cls(500, {"ok": False, "error": message})

    @classmethod
    def file(cls, path, content_type: str = "application/octet-stream") -> Response:
        try:
            data = path.read_bytes()
        except OSError as exc:
            return cls(500, {"ok": False, "error": f"读取文件失败: {exc}"})
        return cls(200, {}, binary=data, content_type=content_type)

    def body(self) -> bytes:
        if self.binary is not None:
            return self.binary
        return json.dumps(self.payload, ensure_ascii=False).encode("utf-8")


def _port_health() -> dict[str, str]:
    """探测常见端口是否在监听。

    注意不要用 connect 探测本服务自己的端口：单线程 HTTP 服务器在
    处理请求时去连自己会一直等到超时，把 status 拖慢。
    自己这个端口直接按「在监听」处理。
    """
    import socket

    own_ports = {8091}
    result: dict[str, str] = {}
    for label, port in (("nav_web", 8081), ("workbench", 8091),
                        ("rosbridge", 9090), ("kpanel", 8080)):
        if port in own_ports:
            result[label] = f"listening:{port}"
            continue
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(0.15)
        try:
            open_ = sock.connect_ex(("127.0.0.1", port)) == 0
        except OSError:
            open_ = False
        finally:
            sock.close()
        result[label] = f"listening:{port}" if open_ else "closed"
    return result


def _from_task(result: TaskResult) -> Response:
    if result.ok:
        return Response(200, result.to_dict())
    return Response(400, result.to_dict())


def _require(data: dict, *keys: str) -> str | None:
    """返回第一个缺失的键名。"""
    for key in keys:
        if key not in data or data[key] in (None, ""):
            return key
    return None


def _number(data: dict, key: str, default: float | None = None) -> float:
    value = data.get(key, default)
    if value is None:
        raise ValueError(f"缺少参数 {key}")
    try:
        return float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"参数 {key} 应为数字，收到 {value!r}") from exc


class Api:
    """把 HTTP 请求映射到任务层。

    所有依赖由构造注入，方便测试时不启动 ROS。
    """

    def __init__(self, context, projects, ground_factory: Callable[[Path], Any] | None = None,
                 *, allow_process: bool = True):
        self.context = context
        self.projects = projects
        self._ground_factory = ground_factory
        self.allow_process = allow_process
        """False 时禁止启动子进程（--no-ros），只让界面联调用。"""
        self._sampler_cache: dict[str, Any] = {}

        self.mapping = MappingTask(context, SensorStack(context))
        self.localize = LocalizeTask(context, SensorStack(context))
        self.navigate = NavigateTask(context)
        self.preprocess = PreprocessTask(context)
        self.package = PackageTask(context)
        self.speed = SpeedLimitTask(context)
        self.lifecycle = Lifecycle(context, self.mapping, self.localize, self.navigate)

        self.actions: dict[str, Callable[[dict], Response]] = {
            "project_create": self._project_create,
            "start": self._mapping_start,
            "finish": self._mapping_finish,
            "keep": self._mapping_keep,
            "rename_and_keep": self._mapping_rename_keep,
            "discard": self._mapping_discard,
            "manual_enable": self._manual_enable,
            "manual_keepalive": self._manual_keepalive,
            "process": self._process,
            "ground_propose": self._ground_propose,
            "level": self._level,
            "package": self._package,
            "localize": self._localize_start,
            "initialpose": self._initial_pose,
            "stop_localization": self._localize_stop,
            "poses_list": lambda d: self.poses_list(str(d.get("project", ""))),
            "pose_add": self._pose_add,
            "pose_update": self._pose_update,
            "pose_remove": self._pose_remove,
            "pose_refine": self._pose_refine,
            "start_nav": self._nav_start,
            "nav_goal": self._nav_goal,
            "nav_execute": self._nav_execute,
            "nav_stop": self._nav_stop,
            "nav_close": self._nav_close,
            "shutdown_navigation": self._shutdown_navigation,
            "stop_motion": self._stop_motion,
            "nav_speed_limit": self._nav_speed,
            "kill_all_services": self._kill_all,
        }

    # ── 读 ────────────────────────────────────────────────
    def scan_grid(self, run_id: str, layers: list[str]) -> Response:
        ros = self.context.ros
        if (not run_id or run_id != self.navigate.run_id or
                self.navigate.controller_mode != "unified_scan" or not self.navigate.active or
                not self.context.runtime.running("nav") or ros is None or not hasattr(ros, "scan_grid")):
            return Response.ok(layers={})
        wanted = sorted(set(layers) & {"scan", "occupied", "inflated"})
        return Response.ok(layers=ros.scan_grid(run_id, wanted), run_id=run_id)

    def cloud(self) -> Response:
        """实时点云的 HTTP 端点，供前端按 2Hz 轮询。

        与 rosbridge 相比只依赖 8091，不必维持 WebSocket 长连接 ——
        原工作台就是这么做的，浏览器兼容性和抗干扰都更好。
        """
        snapshot = self.context.ros_snapshot()
        meta = snapshot.get("cloud") or {}
        if not meta.get("count"):
            return Response.ok(points=[], frame="", stamp=0.0, count=0)

        # 直接从 RosBridge 取最近一帧的点
        ros = getattr(self.context, "ros", None)
        sample = None
        if ros is not None and hasattr(ros, "cloud_sample"):
            sample = ros.cloud_sample()
        points = getattr(sample, "points", None) or []
        return Response.ok(
            points=points,
            frame=getattr(sample, "frame_id", "") if sample else "",
            stamp=getattr(sample, "stamp", 0.0) if sample else 0.0,
            count=meta.get("count", 0),
        )

    def status(self) -> Response:
        """一次性返回前端需要的全部状态。

        字段对齐原工作台：files / processes / logs / services / orphans /
        telemetry / navigation 都在这里，前端只调这一个端点就能刷新整个界面。
        """
        snapshot = self.context.ros_snapshot()
        runtime = self.context.runtime

        files = self._list_pcd_files()

        # 进程与端口
        processes: dict[str, dict] = {}
        for name in runtime.names():
            processes[name] = {
                "pid": runtime.pid(name),
                "returncode": None if runtime.running(name) else 0,
            }
        services = _port_health()

        # 日志尾部
        logs: dict[str, str] = {}
        log_dir = Path(getattr(runtime, "workspace", ".")) / "log" / "workbench"
        if log_dir.is_dir():
            for path in log_dir.glob("*.log"):
                try:
                    with path.open("rb") as handle:
                        handle.seek(max(0, path.stat().st_size - 6000))
                        logs[path.stem] = handle.read().decode(errors="replace")
                except OSError:
                    continue

        navigation = dict(
            started=self.navigate.active,
            path=snapshot.get("path") or {},
            goal=self.navigate.goal,
            controller_mode=self.navigate.controller_mode,
            stopped=self.navigate._stopped,
        )

        session = self.lifecycle.observe(snapshot)
        telemetry = dict(
            trajectory=snapshot.get("trajectory") or [],
            pose=snapshot.get("odometry"),
            cloud=snapshot.get("cloud") or {},
        )

        # snapshot 里已含 controller / localization / cloud 等，不要重复传
        return Response.ok(
            mode=self._mode(),
            files=sorted(files),
            projects=self.projects.list(),
            processes=processes,
            services=services,
            logs=logs,
            orphans=[],
            telemetry=telemetry,
            navigation=navigation,
            **snapshot,
            tasks={
                "mapping": self.mapping.status(),
                "localization": self.localize.status(),
                "navigation": self.navigate.status(),
            },
            readiness=session["navigation"]["readiness"],
            session=session,
        )

    def projects_list(self) -> Response:
        return Response.ok(projects=self.projects.list())

    def project_detail(self, name: str) -> Response:
        try:
            project = self.projects.get(name)
        except KeyError:
            return Response.missing("项目")
        return Response.ok(project=project.summary(),
                           pcds=[p.name for p in project.pcd_candidates()],
                           poses=[p.to_dict() for p in project.poses_store().list()])

    def project_pcd(self, project_name: str, stage: str = "auto") -> Response:
        """返回项目某个阶段的 PCD，供 3D 预览。

        stage 取 raw / prepared / leveled / bundle，或 auto 自动挑最靠后的。
        建图时用它对比处理前后，比在文件系统里翻目录直观。
        """
        try:
            project = self.projects.get(project_name)
        except KeyError:
            return Response.missing("项目")

        if stage == "auto":
            stage = project.stage
            if stage == "empty":
                return Response.missing("项目点云")
        if stage not in ("raw", "prepared", "leveled", "bundle"):
            return Response.bad(f"未知阶段: {stage}，应为 raw/prepared/leveled/bundle")
        if project.legacy and stage != project.stage:
            return Response.bad("旧格式项目没有该阶段的数据")

        candidate = project.stage_pcd(stage)
        return Response.file(candidate) if candidate else Response.missing(f"{stage} 阶段的 PCD")

    def preview(self, relative_file: str, max_points: int = 120000) -> Response:
        """预览任意 PCD：返回抽稀后的点与包围盒，供 3D 显示。

        与 /api/pcd 的区别：这个返回 JSON（点 + 范围），前端能直接画，
        并且能显示点数与 XYZ 范围做质量判断。
        """
        if not relative_file:
            return Response.bad("缺少 file 参数")
        root = Path(getattr(self.projects, "maps_root", ".")).resolve()
        target = (root / relative_file).resolve()
        try:
            target.relative_to(root)
        except ValueError:
            return Response.bad("路径越界")
        if not target.is_file():
            return Response.missing("文件")

        try:
            import numpy as np
            from ..maps.preview import sample_binary_pcd

            result = sample_binary_pcd(target, max_points)
            if result is not None:
                count, sampled = result
                bounds = sampled  # Do not scan the full file for spatial extrema.
                sampled_bounds = count > len(sampled)
            else:
                if target.stat().st_size > 256 * 1024 * 1024:
                    return Response.bad("超大预览需要未压缩 binary PCD，以免加载耗尽内存")
                import open3d as o3d

                cloud = o3d.io.read_point_cloud(str(target))
                points = np.asarray(cloud.points)
                bounds = points[np.isfinite(points).all(axis=1)]
                count = len(bounds)
                step = max(1, -(-count // max_points))
                sampled = bounds[::step]
                sampled_bounds = False
            if not len(sampled):
                return Response.bad("预览没有有效点")
            return Response.ok(
                file=relative_file, count=int(count),
                points=np.round(sampled.astype(float), 3).tolist(),
                min=np.round(bounds.astype(float).min(axis=0), 2).tolist(),
                max=np.round(bounds.astype(float).max(axis=0), 2).tolist(),
                sampled_bounds=sampled_bounds,
            )
        except (ValueError, KeyError, IndexError) as exc:
            return Response.bad(f"无法预览 PCD: {exc}")
        except Exception as exc:  # noqa: BLE001
            return Response.server_error(f"读取点云失败: {exc}")

    def layers(self, project_name: str, max_points: int = 50000) -> Response:
        """读取项目的规划层（可通行/禁行/风险/占据）。

        数据来自打包时生成的 navigation/layers.npz，不在请求时重算。
        点太多时按步长抽稀，避免一次返回几十 MB。
        """
        try:
            project = self.projects.get(project_name)
        except KeyError:
            return Response.missing("项目")

        bundle = project.root if project.legacy else project.bundle_dir
        layers_file = bundle / "navigation" / "layers.npz"
        occupied_file = bundle / "occupied_preview.npz"
        if not layers_file.is_file() and not occupied_file.is_file():
            return Response.bad("该项目没有规划层，请先完成打包")

        result: dict[str, dict] = {}
        metadata: dict = {}
        try:
            import numpy as np

            if layers_file.is_file():
                with np.load(layers_file, allow_pickle=False) as data:
                    for name in ("traversable", "preblocked", "risk"):
                        key = f"{name}_points"
                        if key not in data:
                            continue
                        points = data[key].reshape(-1, 3)
                        step = max(1, -(-len(points) // max_points))
                        result[name] = {
                            "count": int(len(points)),
                            "points": points[::step].tolist(),
                        }
            if occupied_file.is_file():
                with np.load(occupied_file, allow_pickle=False) as data:
                    points = data["points"].reshape(-1, 3)
                    step = max(1, -(-len(points) // max_points))
                    result["occupied"] = {
                        "count": int(len(points)),
                        "points": points[::step].tolist(),
                    }
            bundle_json = bundle / "bundle.json"
            if bundle_json.is_file():
                metadata = json.loads(bundle_json.read_text(encoding="utf-8"))
        except (OSError, ValueError, KeyError) as exc:
            return Response.bad(f"读取规划层失败: {exc}")

        return Response.ok(layers=result, metadata=metadata)

    def poses_list(self, project_name: str) -> Response:
        try:
            project = self.projects.get(project_name)
        except KeyError:
            return Response.missing("项目")
        store = project.poses_store()
        return Response.ok(
            poses=[p.to_dict() for p in store.list()],
            stale=store.is_stale(),
            radar_height=project.radar_height,
            radar_height_source=project.radar_height_source,
        )

    # ── 写 ────────────────────────────────────────────────
    #: 会拉起 ROS 进程的动作。--no-ros 时直接拒绝，避免误启动机器人侧服务。
    PROCESS_ACTIONS = frozenset({
        "start", "localize", "start_nav", "nav_execute", "kill_all_services", "shutdown_navigation", "stop_motion",
    })

    def dispatch(self, action: str, data: dict) -> Response:
        handler = self.actions.get(action)
        if handler is None:
            return Response.bad(f"未知操作: {action}")
        if not self.allow_process and action in self.PROCESS_ACTIONS:
            return Response.bad(
                "当前以 --no-ros 运行，不能启动 ROS 服务；"
                "需要实际操作请去掉 --no-ros 重新启动")
        try:
            if action in self.lifecycle.COMMANDS:
                with self.lifecycle.command(action):
                    return handler(data)
            return handler(data)
        except ValueError as exc:
            return Response.bad(str(exc))
        except KeyError as exc:
            return Response.bad(f"找不到: {exc}")
        except Exception as exc:              # noqa: BLE001 - 兜底，避免 500 裸奔
            return Response.server_error(f"{type(exc).__name__}: {exc}")

    #: PCD 清单缓存（10 秒），避免每秒 status 都去遍历上 G 的目录
    _files_cache: tuple[float, list[str]] | None = None

    def _list_pcd_files(self) -> list[str]:
        now = time.time()
        cached = self._files_cache
        if cached and now - cached[0] < 10.0:
            return list(cached[1])

        files: list[str] = []
        maps_root = Path(getattr(self.projects, "maps_root", "."))
        if maps_root.is_dir():
            for pcd in maps_root.rglob("*.pcd"):
                relative = pcd.relative_to(maps_root)
                if any(part.startswith(".") for part in relative.parts):
                    continue
                try:
                    if pcd.stat().st_size:
                        files.append(str(relative))
                except OSError:
                    continue
        files.sort()
        self._files_cache = (now, files)
        return list(files)

    def _mode(self) -> str:
        if self.navigate.active:
            return "navigating"
        if self.localize.active:
            return "localizing"
        if self.mapping.active:
            return "mapping"
        return "idle"

    # ── 项目 ──────────────────────────────────────────────
    def _project_create(self, data: dict) -> Response:
        name = str(data.get("name", "")).strip()
        if not name:
            return Response.bad("请填写项目名称")
        project = self.projects.create(name)
        return Response.ok(project=project.summary())

    def _project_of(self, data: dict):
        name = str(data.get("project", "")).strip()
        if not name:
            raise ValueError("缺少参数 project")
        return self.projects.get(name)

    # ── 建图 ──────────────────────────────────────────────
    def _mapping_start(self, data: dict) -> Response:
        if self.localize.active or self.navigate.active:
            return Response.bad("请先结束当前定位/导航会话，再开始建图")
        return _from_task(self.mapping.start())

    def _mapping_finish(self, data: dict) -> Response:
        name = str(data.get("name", "")).strip()
        if not name:
            return Response.bad("请给这次建图起个名字")
        return _from_task(self.mapping.finish(self.projects, name))

    def _mapping_keep(self, data: dict) -> Response:
        """保留本次录制（不改名，兼容旧前端）。"""
        project = data.get("project")
        if not project:
            return Response.bad("请指定要保留的项目名")
        try:
            found = self.projects.get(str(project))
        except KeyError:
            return Response.missing("项目")
        return Response.ok(message="已保留", project=found.summary())

    def _mapping_rename_keep(self, data: dict) -> Response:
        """保存建图并命名。

        建图结束时先用临时名归档，用户点「保存地图」才起正式名字。
        这样命名发生在看到点云之后，比一开始就要求起名更合理。

        命名 = 把目录改成 `<日期>_<名称>`，并更新 project.json 里的
        name 字段。目录已存在同名时自动加后缀。
        """
        import shutil

        project_name = str(data.get("project", "")).strip()
        new_name = str(data.get("name", "")).strip()
        if not project_name:
            return Response.bad("缺少 project")
        if not new_name:
            return Response.bad("请给这张地图起个名字")
        try:
            found = self.projects.get(project_name)
        except KeyError:
            return Response.missing("项目")
        if found.legacy:
            return Response.bad("旧格式地图包不能改名")

        resolved = self.projects.unique_name(new_name)
        target = found.root.parent / resolved
        try:
            if found.root != target:
                shutil.move(str(found.root), str(target))
            moved = self.projects.get(target.name)
            moved.name = new_name
            moved.save()
        except OSError as exc:
            return Response.server_error(f"重命名失败: {exc}")

        # 同时返回目录名：重名时 name 会重复，用目录名才唯一
        summary = moved.summary()
        summary["folder"] = moved.root.name
        # 归档完成，清掉内存里残留的实时点云
        ros = getattr(self.context, "ros", None)
        if ros is not None and hasattr(ros, "clear_cloud"):
            ros.clear_cloud()
        return Response.ok(message="已保存", project=summary)

    def _mapping_discard(self, data: dict) -> Response:
        """放弃本次录制。

        只允许删除未完成打包的项目，已完成的不删（要删请手动处理）。
        """
        import shutil

        project = data.get("project")
        if not project:
            return Response.bad("请指定要放弃的项目名")
        try:
            found = self.projects.get(str(project))
        except KeyError:
            return Response.missing("项目")
        if found.legacy:
            return Response.bad("旧格式地图包不能删除")
        if found.stage == "bundle":
            return Response.bad("已完成打包的项目不能从这里删除")
        shutil.rmtree(found.root, ignore_errors=True)
        ros = getattr(self.context, "ros", None)
        if ros is not None and hasattr(ros, "clear_cloud"):
            ros.clear_cloud()
        return Response.ok(message="已放弃并删除")

    # ── 手动控制 ──────────────────────────────────────────
    def _manual_enable(self, data: dict) -> Response:
        """打开手动控制授权。

        注意：这会让桥请求使能机器人，必须有独立急停在手。
        """
        published = self.context.publish_action(
            "manual_enable", {"enabled": True})
        if not published:
            return Response.bad("手动授权下发失败，请检查导航服务是否启动")
        self._manual_deadline = time.time() + float(data.get("ttl", 3.0))
        return Response.ok(message="手动控制已授权，注意保持急停")

    def _manual_keepalive(self, data: dict) -> Response:
        """保持手动授权有效。前端需周期性调用。"""
        self._manual_deadline = time.time() + float(data.get("ttl", 3.0))
        published = self.context.publish_action("manual_keepalive", {})
        if not published:
            return Response.bad("保活失败")
        return Response.ok(message="已保活")

    # ── 预处理 ────────────────────────────────────────────
    def _process(self, data: dict) -> Response:
        project = self._project_of(data)
        # 无控件流程固定默认 5 cm；兼容旧页面传来的 null / 空字符串。
        voxel = 0.05 if data.get("voxel") in (None, "") else _number(data, "voxel")
        return _from_task(self.preprocess.run(project, source=data.get("source"),
                                              voxel=voxel))

    def _ground_propose(self, data: dict) -> Response:
        """识别地面候选，并把候选平面的点返回给前端高亮显示。

        原工作台就是画绿色平面让用户目视确认，这里保持同样的做法。
        """
        project = self._project_of(data)
        result = self.preprocess.propose_ground(project, source=data.get("source"))
        if not result.ok:
            return _from_task(result)

        # 补上每个候选的采样点（最多 2 万点，够看形状）
        pcd = self.preprocess._current_pcd(project, data.get("source"))
        if pcd is not None:
            try:
                import numpy as np

                import workbench_ground

                raw = workbench_ground.propose(pcd)
                for index, candidate in enumerate(result.data.get("candidates", [])):
                    points = raw[index].get("points") if index < len(raw) else None
                    if points:
                        arr = np.asarray(points, dtype=float)
                        step = max(1, len(arr) // 20000)
                        result.data["candidates"][index]["points"] = arr[::step].tolist()
            except Exception:  # noqa: BLE001 - 加点失败不影响主流程
                pass

        return _from_task(result)

    def _level(self, data: dict) -> Response:
        project = self._project_of(data)
        index = int(_number(data, "candidate", 0))
        confirmed = data.get("confirmed")
        if confirmed is not True:
            return Response.bad("请先目视确认候选平面（confirmed 必须为 true）")
        return _from_task(self.preprocess.level(project, index,
                                                source=data.get("source")))

    def _package(self, data: dict) -> Response:
        project = self._project_of(data)
        resolution = 0.3 if data.get("resolution") in (None, "") else _number(data, "resolution")
        radius = 0.25 if data.get("robot_radius") in (None, "") else _number(data, "robot_radius")
        return _from_task(self.package.run(project, resolution=resolution,
                                           robot_radius=radius))

    # ── 定位 ──────────────────────────────────────────────
    def _localize_start(self, data: dict) -> Response:
        if self.mapping.active or self.navigate.active:
            return Response.bad("请先结束建图或当前导航会话，再启动新的定位")
        project = self._project_of(data)
        sampler = self._sampler(project)
        initial = None
        if data.get("manual_pose"):
            manual = data["manual_pose"]
            initial = dict(
                x=_number(manual, "x"), y=_number(manual, "y"),
                yaw=_number(manual, "yaw", 0.0),
                roll=_number(manual, "roll", 0.0),
                pitch=_number(manual, "pitch", 0.0),
                z=_number(manual, "z", 0.0) if manual.get("z") is not None
                else (sampler.resolve_z(float(manual["x"]), float(manual["y"]),
                                        project.radar_height) if sampler else project.radar_height),
            )
        return _from_task(self.localize.start(
            project=project,
            backend=str(data.get("backend", "open3d")),
            pose_id=str(data.get("pose_id") or "") or None,
            initial_pose=initial,
            ground_sampler=sampler,
        ))

    def _initial_pose(self, data: dict) -> Response:
        """手动提交初始位姿。

        两条路径：
        两个后端均通过 /initialpose 接收地图中的 IMU/body 位置和朝向。
        角度统一为弧度；C++ 节点收到后撤销旧定位并重新验证。
        这不是直接指定 map<-camera_init，需结合当前里程计与重力换算。
        """
        project = self._project_of(data)
        pose = data.get("manual_pose") or data
        try:
            x = _number(pose, "x")
            y = _number(pose, "y")
            yaw = _number(pose, "yaw", 0.0)
        except ValueError as exc:
            return Response.bad(str(exc))

        z_value = pose.get("z")
        if z_value is None:
            sampler = self._sampler(project)
            z_value = (sampler.resolve_z(x, y, project.radar_height)
                       if sampler else project.radar_height)

        published = self.context.publish_initial_pose(
            x, y, float(z_value), yaw)
        if not published:
            return Response.bad("初始位姿发布失败，请检查 ROS 连接")
        return Response.ok(
            message="初始位姿已提交",
            pose=dict(x=x, y=y, z=float(z_value), yaw=yaw),
        )

    def _localize_stop(self, data: dict) -> Response:
        if self.navigate.active:
            return Response.bad("导航栈仍在运行，请使用结束导航关闭整套会话")
        return _from_task(self.localize.stop())

    def _sampler(self, project):
        pcd = project.localization_pcd()
        if pcd is None:
            return None
        key = str(pcd)
        if key in self._sampler_cache:
            return self._sampler_cache[key]
        if self._ground_factory is None:
            return None
        try:
            sampler = self._ground_factory(pcd)
        except Exception:                     # noqa: BLE001 - 采样失败不应阻塞定位启动
            return None
        self._sampler_cache[key] = sampler
        return sampler

    # ── 点位 ──────────────────────────────────────────────
    def _pose_add(self, data: dict) -> Response:
        project = self._project_of(data)
        name = str(data.get("name", "")).strip()
        if not name:
            return Response.bad("请填写点位名称")
        store = project.poses_store()
        z = data.get("z")
        pose = store.add(
            name=name,
            x=_number(data, "x"), y=_number(data, "y"),
            z=float(z) if z is not None else float("nan"),
            yaw=_number(data, "yaw", 0.0),
            roll=_number(data, "roll", 0.0),
            pitch=_number(data, "pitch", 0.0),
            notes=str(data.get("notes", "")),
        )
        return Response.ok(pose=pose.to_dict())

    def _pose_update(self, data: dict) -> Response:
        project = self._project_of(data)
        pose_id = str(data.get("id", "")).strip()
        if not pose_id:
            return Response.bad("缺少参数 id")
        fields = {k: v for k, v in data.items()
                  if k in ("name", "notes", "yaw", "roll", "pitch")}
        if "x" in data:
            fields["x"] = _number(data, "x")
        if "y" in data:
            fields["y"] = _number(data, "y")
        if "z" in data and data["z"] is not None:
            fields["z"] = _number(data, "z")
        pose = project.poses_store().update(pose_id, **fields)
        return Response.ok(pose=pose.to_dict())

    def _pose_remove(self, data: dict) -> Response:
        project = self._project_of(data)
        pose_id = str(data.get("id", "")).strip()
        if not pose_id:
            return Response.bad("缺少参数 id")
        project.poses_store().remove(pose_id)
        return Response.ok(removed=pose_id)

    def _pose_refine(self, data: dict) -> Response:
        project = self._project_of(data)
        pose_id = str(data.get("id", "")).strip()
        if not pose_id:
            return Response.bad("缺少参数 id")
        status = self.context.ros_snapshot().get("localization") or {}
        status["_ground_sampler"] = self._sampler(project)
        return _from_task(self.localize.refine_pose(project, pose_id, status))

    # ── 导航 ──────────────────────────────────────────────
    def _nav_start(self, data: dict) -> Response:
        if self.mapping.active:
            return Response.bad("正在建图，不能同时启动导航")
        project = self._project_of(data)
        if self.localize.active and self.localize.project and self.localize.project.root != project.root:
            return Response.bad("导航地图必须与当前定位地图一致，请先结束当前会话")
        return _from_task(self.navigate.start(
            project=project,
            controller_mode=str(data.get("controller_mode", "unified")),
        ))

    def _nav_goal(self, data: dict) -> Response:
        pose_id = data.get("pose_id")
        if pose_id:
            project = self._project_of(data)
            if self.navigate.active and self.navigate.project and self.navigate.project.root != project.root:
                return Response.bad("目标点位必须属于当前导航地图")
            try:
                pose = project.poses_store().get(str(pose_id))
            except KeyError:
                return Response.missing("点位")
            values = (pose.x, pose.y, pose.z, pose.yaw)
        else:
            if data.get("x") is None or data.get("y") is None:
                return Response.bad("请先选择目的地点位，或在地图上选点（目标坐标不完整）")
            values = (_number(data, "x"), _number(data, "y"),
                      _number(data, "z", 0.0), _number(data, "yaw", 0.0))
        if not all(math.isfinite(value) for value in values):
            return Response.bad("目标坐标无效，请重新选择或标定目的地点位")
        result = self.navigate.set_goal(*values)
        if result.ok and pose_id:
            self.navigate._goal["pose_id"] = str(pose_id)
        return _from_task(result)

    def _nav_execute(self, data: dict) -> Response:
        motion_interface = getattr(self.context.ros, "motion_interface", "")
        real_motion = isinstance(motion_interface, str) and bool(motion_interface)
        if real_motion or any(key in data for key in ("server_id", "run_id", "goal_revision")):
            if (data.get("server_id") != self.lifecycle.server_id or
                    data.get("run_id") != self.navigate.run_id or
                    data.get("goal_revision") != self.navigate._goal_revision):
                return Response.bad("导航会话或目标已变更，请重新确认当前目标后执行")
        snapshot = self.context.ros_snapshot()
        readiness = self.lifecycle.observe(snapshot)["navigation"]["readiness"]
        if not readiness["ready"]:
            return Response.bad("不能执行：" + "；".join(readiness["reasons"]), readiness=readiness)
        return _from_task(self.navigate.execute(snapshot))

    def _nav_stop(self, data: dict) -> Response:
        return _from_task(self.navigate.stop(full=False))

    def _nav_close(self, data: dict) -> Response:
        return _from_task(self.navigate.stop(full=True))

    def _nav_speed(self, data: dict) -> Response:
        return _from_task(self.speed.set(_number(data, "limit")))

    def _shutdown_navigation(self, data: dict) -> Response:
        operation = self.lifecycle.request_shutdown()
        return Response.ok(operation=operation, message="已受理关停请求，完成情况请查看会话状态")

    def _stop_motion(self, data: dict) -> Response:
        published = self.context.publish_stop()
        self.navigate._stopped = True
        self.navigate._executing = False
        if not published:
            return Response.bad("停车请求未完整发送，请检查控制链路或使用实体急停")
        return Response.ok(message="已发送停车请求，尚不代表机械停止已确认")

    # ── 全局 ──────────────────────────────────────────────
    def _kill_all(self, data: dict) -> Response:
        return self._shutdown_navigation(data)
