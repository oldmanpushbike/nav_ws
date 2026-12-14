"""建图与定位任务。

建图：启动传感器 + LIO，结束后把原始点云归档到项目 01_raw。
定位：启动传感器 + LIO + 定位后端，支持从命名点位启动并自动补 z。

两者共享「启动传感器链」的逻辑，抽成 _start_sensor_stack，避免重复。
"""

from __future__ import annotations

import shutil
import time
from pathlib import Path
from typing import Any

from .base import Task, TaskContext, TaskResult

_WS_ROOT = Path(__file__).resolve().parents[2]

#: LIO 每次建图都写这个文件（覆盖），用 mtime 判断本次是否产生新数据。
_RAW_SCANS = _WS_ROOT / "src/FAST_LIO_ROS2/PCD/scans.pcd"

#: 传感器启动后等待 LIO 初始化的秒数。太快取点云会拿到空图。
LIO_WARMUP = 8.0


class SensorStack:
    """传感器 + LIO 的启动与停止。建图和定位都用它。"""

    def __init__(self, context: TaskContext):
        self.context = context

    def start(self, *, params_file: Path | None = None,
              save_map: bool = False, warmup: float = LIO_WARMUP) -> TaskResult:
        """启动传感器，**立即返回**，不等 LIO 预热。

        原来这里同步等最多 8 秒，前端点「开始建图」后请求一直挂着，
        界面看起来像卡死；HTTP 服务也会被这一个请求占住。
        现在改成：拉起进程就返回，就绪与否由 status 的 cloud/odometry
        新鲜度判断，前端轮询即可。
        """
        runtime = self.context.runtime
        if runtime.running("livox") or runtime.running("fastlio"):
            return TaskResult.failure("传感器已在运行，请先停止再启动")

        try:
            # 前端 3D 视图靠 rosbridge 拿实时点云，没有它实时按钮永远是空的。
            # 建图与定位都需要，所以在这里统一拉起。
            if not runtime.running("rosbridge"):
                args = ["ros2", "launch", "rosbridge_server", "rosbridge_websocket_launch.xml"]
                interface = getattr(self.context.ros, "motion_interface", "")
                if isinstance(interface, str) and interface:
                    args.append("address:=127.0.0.1")  # Phone UI uses HTTP, not this unauthenticated ROS socket.
                runtime.spawn("rosbridge", args, ports=(9090,))
            runtime.spawn("livox", ["ros2", "launch", "livox_ros_driver2",
                                    "msg_MID360s_launch.py"])
            lio_args = ["ros2", "run", "fast_lio", "fastlio_mapping", "--ros-args",
                        "--params-file", str(params_file or
                                              _WS_ROOT / "src/FAST_LIO_ROS2/config/mid360.yaml")]
            # 建图必须显式开启退出时全图保存；定位不可覆盖录制文件。
            lio_args += ["-p", f"pcd_save.pcd_save_en:={'true' if save_map else 'false'}",
                         "-p", "pcd_save.interval:=-1"]
            runtime.spawn("fastlio", lio_args)
        except Exception as exc:              # noqa: BLE001 - 拉起失败要回滚
            self.stop()
            return TaskResult.failure(f"启动传感器失败: {exc}")

        # 确认进程起来了，但不要等太久（前端不该被阻塞）。
        #
        # `ros2 run` 先起包装进程，真正的节点要等一会儿才出现在进程表里。
        # 原来固定 sleep 0.8 秒后查一次，经常还没起来就误判成「立即退出」，
        # 于是把刚要启动的 LIO 自己杀掉 —— 表现为「点了开始建图，进程数 0」。
        # 改成在 3 秒内轮询，起来就返回。
        deadline = time.monotonic() + 3.0
        started = False
        while time.monotonic() < deadline:
            if runtime.running("fastlio"):
                started = True
                break
            time.sleep(0.2)

        if not started:
            self.stop()
            return TaskResult.failure(
                "LIO 启动失败，请检查雷达连接与 logs/workbench/fastlio.log")

        return TaskResult.success("传感器已启动，等待点云…")

    def stop(self) -> list[str]:
        """停掉传感器。

        注意不停 rosbridge：它给前端提供实时数据，建图结束后用户
        还要看状态、做定位，关掉会让 3D 视图立刻变空。
        """
        return self.context.runtime.stop("fastlio", "livox")


class MappingTask(Task):
    """建图：录制点云，结束后归档到项目目录。"""

    process_names = ("livox", "fastlio")
    timeout = 3600.0

    def __init__(self, context: TaskContext, stack: SensorStack | None = None):
        super().__init__(context)
        self._stack = stack or SensorStack(context)
        self._started_mtime = 0.0

    def _start(self, **kwargs: Any) -> TaskResult:
        self._started_mtime = _RAW_SCANS.stat().st_mtime if _RAW_SCANS.is_file() else 0.0
        result = self._stack.start(params_file=kwargs.get("params_file"), save_map=True)
        if not result.ok:
            return result
        return TaskResult.success("建图已开始，请手动移动机器人")

    def stop(self) -> TaskResult:
        self._stack.stop()
        self._active = False
        self._started_at = None
        self.context.emit("task_stopped", {"task": type(self).__name__})
        return TaskResult.success("已停止录制")

    def finish(self, projects: Any, name: str) -> TaskResult:
        """结束建图并把原始数据归档到新项目。

        无论成功还是失败，**必须停掉 LIO 与雷达**：否则节点一直占着
        设备与话题，下次「开始建图」会报「已在运行」，用户只能手动清理。
        原工作台用 finally 保证这一点，这里照做。
        """
        try:
            # FAST-LIO 在 spin 退出后才写完整 scans.pcd。
            # 必须等待托管进程退出，绝不能先复制旧文件再停止。
            held = self._stack.stop()
            if held:
                return TaskResult.failure("停止录制未完成，不能归档：" + ", ".join(held))
            if not name.strip():
                return TaskResult.failure("请给这次建图起个名字")
            if not _RAW_SCANS.is_file():
                return TaskResult.failure("没有找到 scans.pcd，请确认建图时雷达有数据")
            if _RAW_SCANS.stat().st_size == 0:
                return TaskResult.failure("scans.pcd 为空，本次建图没有有效点云")
            if _RAW_SCANS.stat().st_mtime <= self._started_mtime:
                return TaskResult.failure(
                    "scans.pcd 不是本次建图产生的，请确认已启动建图")

            project = projects.create(name)
            shutil.copy2(_RAW_SCANS, project.raw_dir / "scans.pcd")
            project.mark_stage("raw", files=["scans.pcd"],
                               source_mtime=_RAW_SCANS.stat().st_mtime)

            return TaskResult.success(
                "已归档",
                project=project.root.name,
                stage=project.stage,
                file=str(project.raw_dir / "scans.pcd"),
            )
        finally:
            self._active = False
            self._started_at = None


class LocalizeTask(Task):
    """定位：启动传感器链 + 定位后端。"""

    process_names = ("livox", "fastlio", "localization")
    timeout = 7200.0

    def __init__(self, context: TaskContext, stack: SensorStack | None = None):
        super().__init__(context)
        self._stack = stack or SensorStack(context)

    def _start(self, **kwargs: Any) -> TaskResult:
        project = kwargs.get("project")
        if project is None:
            return TaskResult.failure("请先选择地图项目")
        pcd = project.localization_pcd()
        if pcd is None:
            return TaskResult.failure("该项目还没有可用于定位的 PCD")

        backend = str(kwargs.get("backend", "open3d")).lower()
        if backend not in ("open3d", "python"):
            return TaskResult.failure(f"未知定位后端: {backend}")

        initial = kwargs.get("initial_pose")
        pose_id = kwargs.get("pose_id")
        sampler = kwargs.get("ground_sampler")
        if pose_id:
            resolved = _resolve_pose(project, pose_id, sampler)
            if not resolved.ok:
                return resolved
            initial = resolved.data["pose"]
        elif initial is None:
            return TaskResult.failure(
                "请选择启动方式：从固定点位启动，或在地图上指定位姿")

        if self.context.ros is not None and hasattr(self.context.ros, "clear_localization"):
            self.context.ros.clear_localization()
        result = self._stack.start(params_file=kwargs.get("params_file"))
        if not result.ok:
            return result

        if backend == "open3d":
            args = ["ros2", "run", "open3d_loc", "open3d_loc_node", "--ros-args",
                    "--params-file", str(_WS_ROOT / "src/open3d_loc_ros2/config/open3d_loc.yaml"),
                    "-p", f"map_path:={pcd}",
                    "-p", "odometry_topic:=/Odometry",
                    "-p", "scan_topic:=/cloud_registered"]
            if initial:
                for key in ("x", "y", "z", "roll", "pitch", "yaw"):
                    if key in initial:
                        args += ["-p", f"init_{key}:={float(initial[key])}"]
        else:
            args = ["ros2", "run", "fast_lio_localization", "global_localization.py",
                    "--ros-args", "-p", f"pcd_map_path:={pcd}",
                    "-p", "automatic_initialization:=false"]

        self.context.runtime.spawn("localization", args)
        self.backend = backend
        self.pose_id = pose_id or ""
        self.initial_pose = initial or {}
        return TaskResult.success(
            "定位已启动" + ("（使用了点位初值）" if pose_id else ""),
            backend=backend,
            pose_id=pose_id or "",
            initial_pose=initial or {},
        )

    def refine_pose(self, project: Any, pose_id: str, status: dict) -> TaskResult:
        """用当前收敛的定位结果更新点位，并把雷达高度记进项目。

        只在定位确实被接受时执行，避免把错误位姿写成「精确点位」。
        """
        if not status.get("accepted"):
            return TaskResult.failure("定位尚未通过匹配，不能用于精化点位")

        transform = status.get("transform")
        if not transform:
            return TaskResult.failure("定位结果缺少位姿矩阵")

        from ..runtime.transforms import body_pose_in_map
        try:
            body = body_pose_in_map(transform, self.context.ros_snapshot().get("odometry"))
        except (ValueError, TypeError, KeyError) as exc:
            return TaskResult.failure(str(exc))
        x, y, z = body["x"], body["y"], body["z"]
        yaw, roll, pitch = body["yaw"], body["roll"], body["pitch"]
        fitness = float(status.get("fitness", 0.0))

        store = project.poses_store()
        pose = store.refine(pose_id, x=x, y=y, z=z, yaw=yaw,
                            roll=roll, pitch=pitch, fitness=fitness)

        sampler = status.get("_ground_sampler")
        if sampler is not None and not project.legacy:
            height = sampler.radar_height_for(x, y, z)
            if height is not None:
                project.set_radar_height(height, source="refined")

        return TaskResult.success(
            "点位已精化",
            pose=pose.to_dict(),
            radar_height=project.radar_height,
            radar_height_source=project.radar_height_source,
        )

    def stop(self) -> TaskResult:
        held = self.context.runtime.stop("localization")
        held += self._stack.stop()
        remaining = [name for name in self.process_names if self.context.runtime.running(name)]
        if held or remaining:
            self._active = bool(remaining)
            return TaskResult.failure("定位关闭未完成：" + "；".join(map(str, held + remaining)), remaining=remaining)
        self._active = False
        self.project = None
        self._started_at = None
        if self.context.ros is not None and hasattr(self.context.ros, "clear_localization"):
            self.context.ros.clear_localization()
        self.context.emit("task_stopped", {"task": type(self).__name__})
        return TaskResult.success("定位已停止")


def _resolve_pose(project: Any, pose_id: str, sampler: Any) -> TaskResult:
    """把点位展开成完整的初始位姿，必要时补 z。"""
    store = project.poses_store()
    try:
        pose = store.get(pose_id)
    except KeyError:
        return TaskResult.failure(f"找不到点位: {pose_id}")

    if store.is_stale():
        return TaskResult.failure(
            "该点位对应的地图已更换，请重新标定后再用")

    z = pose.z
    if not pose.has_full_pose:
        if sampler is None:
            return TaskResult.failure(
                f"点位「{pose.name}」还没有精化过，缺少 z。请先精化该点位")
        z = sampler.resolve_z(pose.x, pose.y, project.radar_height)

    return TaskResult.success(
        "位姿已解析",
        pose=dict(x=pose.x, y=pose.y, z=z, yaw=pose.yaw,
                  roll=pose.roll, pitch=pose.pitch,
                  source=pose.source),
    )
