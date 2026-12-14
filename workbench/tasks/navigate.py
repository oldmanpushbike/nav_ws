"""导航任务：启动导航栈、下发目标、判断路径就绪、执行与停止。

与旧工作台的关键差别
- 「路径就绪」不能靠本地画线，必须等规划器真的发布 /planned_path
- 执行前要有定位有效 + 路径新鲜两个前提，缺一不可
- 停止是 nav_stop（重新规划后才能再执行），不是「沿原时间轴继续」
"""

from __future__ import annotations

from pathlib import Path
import math
import time
import uuid
from typing import Any

from .base import Task, TaskContext, TaskResult

_WS_ROOT = Path(__file__).resolve().parents[2]

#: 路径多久算过期。控制器轨迹超时是 3 秒，规划器会周期重发；
#: 30 秒还没新路径，说明规划器已经停了，此时执行等于盲目运动。
PATH_MAX_AGE = 30.0
PLAN_TIMEOUT = 12.0

#: 定位 fitness 低于这个值不允许执行。
MIN_FITNESS = 0.5


class NavigateTask(Task):
    """导航栈的生命周期。"""

    process_names = ("nav", "bridge")
    timeout = 3600.0

    def __init__(self, context: TaskContext):
        super().__init__(context)
        self._controller_mode = "unified"
        self.robot_radius: float | None = None
        self.direct_drive = False
        self._goal: dict | None = None
        self._stopped = False
        self._executing = False
        self._goal_revision = 0
        self._goal_requested_at: float | None = None
        self.run_id = ""

    def _start(self, **kwargs: Any) -> TaskResult:
        project = kwargs.get("project")
        if project is None:
            return TaskResult.failure("请先选择地图项目")
        if project.stage != "bundle" or project.stage_pcd("bundle") is None:
            return TaskResult.failure("该项目还没有完成打包，不能用于导航")
        package = project.navigation_package()
        if package is None:
            return TaskResult.failure("找不到完整的导航地图包，请重新打包后再启动导航")
        try:
            radius = project.navigation_radius()
        except ValueError as exc:
            return TaskResult.failure(str(exc))

        mode = str(kwargs.get("controller_mode", "unified")).lower()
        direct_drive = mode == "unified_direct"
        if mode not in ("unified", "unified_scan", "unified_direct", "d1", "scan"):
            return TaskResult.failure(f"未知控制器: {mode}")
        interface = getattr(self.context.ros, "motion_interface", "")
        if not isinstance(interface, str):
            interface = ""
        scan_drive = getattr(self.context.ros, "scan_drive", False) is True
        if direct_drive and not scan_drive:
            return TaskResult.failure("连续直跟需要正常实机工作台")
        if direct_drive:
            mode = "unified"
        elif scan_drive and mode == "unified":
            mode = "unified_scan"
        if interface and mode not in ("unified", "unified_scan"):
            return TaskResult.failure("实机低速联调只支持统一控制器")
        motion = bool(interface and (mode == "unified" or scan_drive))
        self._controller_mode = mode
        self.direct_drive = direct_drive
        self.run_id = uuid.uuid4().hex
        self._stopped = False
        self._goal = None
        self._goal_requested_at = None
        self._executing = False

        # 让导航栈复用已有的 rosbridge（建图时已按需要拉起），
        # 避免两个实例抢 9090。launch_web 保持 false 就不会再起一个。
        args = ["ros2", "launch", str(_WS_ROOT / "scripts/workbench_navigation.launch.py"),
                f"controller_mode:={mode}", "launch_web:=false",
                f"package_path:={package}", f"radius:={radius}"]
        # 启动栈仅用于预览，先撤销运动使能；只有明确执行才重新使能。
        if not self.context.publish_stop():
            return TaskResult.failure("无法禁用运动输出，拒绝启动导航栈")
        if scan_drive:
            self.context.ros.set_direct_drive(direct_drive)
        if motion:
            args.append("direct_drive:=true" if direct_drive else
                        "scan_drive:=true" if scan_drive else "motion_test:=true")
        self.context.runtime.spawn("nav", args)
        if motion:
            try:
                self.context.runtime.spawn("bridge", [
                    "ros2", "run", "go2w_cmd_bridge", "go2w_cmd_bridge", "--ros-args",
                    "-p", f"network_interface:={interface}", "-p", "start_enabled:=false",
                    "-p", "max_vx:=0.35" if scan_drive else "max_vx:=0.12",
                    "-p", "max_vy:=0.10" if scan_drive else "max_vy:=0.04",
                    "-p", "max_vyaw:=0.60" if scan_drive else "max_vyaw:=0.25",
                    "-p", "cmd_timeout:=0.25", "-r", "/cmd_vel:=/workbench/motion/cmd_vel",
                    "-r", "/go2w_cmd_enable:=/workbench/motion/go2w_cmd_enable",
                    "-r", "/go2w_cmd_enabled:=/workbench/motion/go2w_cmd_enabled",
                    "-r", "/go2w_control_heartbeat:=/workbench/motion/heartbeat" if scan_drive
                    else "/go2w_control_heartbeat:=/workbench/motion/unused_heartbeat",
                ])
            except Exception:
                self.context.runtime.stop("nav", "bridge")
                return TaskResult.failure("无法启动托管命令桥，请检查网卡和命令桥日志")
        self.robot_radius = radius
        return TaskResult.success(f"导航栈已启动（规划半径 {radius:g} m）",
                                  controller_mode=mode, robot_radius=radius)

    # ── 目标 ──────────────────────────────────────────────
    def set_goal(self, x: float, y: float, z: float, yaw: float = 0.0,
                 frame_id: str = "map") -> TaskResult:
        if not self._active:
            return TaskResult.failure("导航栈还没启动")
        if not self.context.runtime.running("nav"):
            return TaskResult.failure("导航进程未运行，请结束导航后重新启动")
        if not self.context.runtime.ros_ready():
            return TaskResult.failure("ROS 未就绪，无法下发目标")
        ros = self.context.ros
        if ros is not None and hasattr(ros, "planner_error"):
            error = ros.planner_error()
            if error:
                return TaskResult.failure(error)

        if self._executing:
            if not self.context.publish_stop():
                return TaskResult.failure("未能撤销上一目标的运动许可，拒绝更换目标")
            self._executing = False
            self._stopped = True
        if self.context.ros is not None and hasattr(self.context.ros, "clear_path"):
            self.context.ros.clear_path()
        requested_at = time.monotonic()
        published = self.context.publish_goal(x, y, z, yaw, frame_id)
        if not published:
            self._stopped = True
            return TaskResult.failure("起终点发布失败，请检查定位和里程计状态")

        self._goal = dict(x=float(x), y=float(y), z=float(z),
                          yaw=float(yaw), frame_id=frame_id)
        self._stopped = False
        self._executing = False
        self._goal_requested_at = requested_at
        self._goal_revision += 1
        return TaskResult.success("目标已下发，等待规划结果", goal=self._goal,
                                  run_id=self.run_id, goal_revision=self._goal_revision)

    # ── 就绪判断 ──────────────────────────────────────────
    def readiness(self, status: dict) -> dict:
        """给出「能不能执行」的判断与原因，前端据此启用按钮。"""
        localization = status.get("localization") or {}
        accepted = bool(localization.get("accepted"))
        fitness = float(localization.get("fitness") or 0.0)

        path = status.get("path") or {}
        path_count = int(path.get("count") or 0)
        path_age = path.get("age")
        path_fresh = bool(path.get("fresh")) and (
            path_age is None or path_age <= PATH_MAX_AGE)

        reasons: list[str] = []
        nav_running = self._active and self.context.runtime.running("nav")
        if self._controller_mode == "unified_scan" and getattr(self.context.ros, "scan_drive", False) is not True:
            reasons.append("当前 SCAN 模式仅供预览，尚未开放实机行走")
        elif nav_running and hasattr(self.context.ros, "motion_blockers"):
            reasons.extend(self.context.ros.motion_blockers())
            if getattr(self.context.ros, "motion_interface", "") and not self.context.runtime.running("bridge"):
                reasons.append("托管命令桥未运行，请查看服务日志")
        if not nav_running:
            reasons.append("导航栈没有运行")
        if not accepted:
            reasons.append("定位未通过匹配")
        elif fitness < MIN_FITNESS:
            reasons.append(f"匹配度过低（{fitness:.2f} < {MIN_FITNESS}）")
        if path_count < 2:
            reasons.append("还没有规划路径")
        elif not path_fresh and self._controller_mode != "unified_scan" and not self.direct_drive:
            reasons.append("直跟轨迹已过期，请重新规划")
        if self._stopped:
            reasons.append("已停止，重新规划后才能执行")
        if self._goal is None:
            reasons.append("还没有设置目标点")
        elif path_count >= 2:
            mismatch = self._path_mismatch(path)
            if mismatch:
                reasons.append(mismatch)

        if self._plan_timed_out(path if not self._path_mismatch(path) and path_count >= 2 else {}):
            reasons.append("规划器未在时限内返回符合当前目标的路径")

        return {
            "ready": not reasons,
            "reasons": reasons,
            "localization_accepted": accepted,
            "fitness": round(fitness, 3),
            "path_points": path_count,
            "path_age": path_age,
        }

    def _path_mismatch(self, path: dict) -> str:
        if self._goal is None:
            return "还没有设置目标点"
        if path.get("frame_id", "map") != "map":
            return "规划路径不在地图坐标系中"
        endpoint = path.get("last_point")
        if endpoint and math.hypot(endpoint[0] - self._goal["x"], endpoint[1] - self._goal["y"]) > 0.5:
            return "规划路径尚未对应当前目标"
        last_yaw = path.get("last_yaw")
        if last_yaw is not None and (not math.isfinite(last_yaw) or
                abs(math.remainder(last_yaw - self._goal["yaw"], math.tau)) > math.radians(5)):
            return "规划路径尚未匹配目的地朝向"
        return ""

    def _plan_timed_out(self, matching_path: dict) -> bool:
        if self._goal_requested_at is None:
            return False
        elapsed = time.monotonic() - self._goal_requested_at
        age = matching_path.get("age")
        return elapsed - (age or 0.0) > PLAN_TIMEOUT

    def plan_status(self, status: dict, *, nav_alive: bool, closing: bool) -> dict:
        """Shared plan lifecycle; preview is independent of motion readiness."""
        path = status.get("path") or {}
        mismatch = self._path_mismatch(path) if path.get("count", 0) >= 2 else ""
        matched = path.get("count", 0) >= 2 and not mismatch
        preview = False
        if self._goal is None:
            state, reason = "idle", "请选择目的地"
        elif closing or self._stopped:
            state, reason = "cancelled", "规划已取消，请重新规划"
        elif not nav_alive:
            state, reason = "failed", "导航进程已退出"
        elif path.get("count") == 0:
            state, reason = "failed", "规划器找不到连通路径，请检查起点和目的地是否可通行"
        elif path.get("count") == 1:
            state, reason = "failed", "起点和目的地落在同一个栅格，请选更远的目标"
        elif self._plan_timed_out(path if matched else {}):
            state, reason = "failed", mismatch or "规划器未返回路径，请检查起点和目标是否可通行"
        elif matched:
            preview = True
            fresh = path.get("fresh") and (path.get("age") or 0) <= PATH_MAX_AGE
            if self._controller_mode == "unified_scan":
                state, reason = "ready", "全局参考路线已发布，SCAN 单独更新局部轨迹"
            elif self.direct_drive:
                state, reason = "ready", "全局路线已发布，直跟模式不主动避障"
            else:
                state, reason = ("ready", "路径已生成") if fresh else ("expired", "路径已过期，仅供预览")
        else:
            state, reason = "planning", "正在等待当前目的地的规划结果"
        return {"state": state, "reason": reason, "preview": preview}

    def execute(self, status: dict) -> TaskResult:
        if self._controller_mode == "unified_scan" and getattr(self.context.ros, "scan_drive", False) is not True:
            return TaskResult.failure("当前 SCAN 模式仅供预览，尚未开放实机行走")
        state = self.readiness(status)
        if not state["ready"]:
            return TaskResult.failure("不能执行：" + "；".join(state["reasons"]),
                                     readiness=state)

        if self._executing:
            return TaskResult.success("执行请求已提交，请查看控制器反馈", already_requested=True)
        published = self.context.publish_action("nav_execute")
        if not published:
            return TaskResult.failure("执行指令发送失败")
        self._stopped = False
        self._executing = True
        return TaskResult.success("已下发执行指令", readiness=state)

    def stop(self, *, full: bool = False) -> TaskResult:
        """停止运动。full=True 时连整个导航栈一起关掉。"""
        if not self._active and not self.context.runtime.running("nav"):
            return TaskResult.failure("导航栈没有运行")

        published = self.context.publish_stop()
        self._stopped = True
        self._executing = False
        if not published and not full:
            return TaskResult.failure("停止指令发送失败，请立即检查机器人控制链路")

        if full:
            held = self.context.runtime.stop("nav", "bridge")
            remaining = [name for name in self.process_names if self.context.runtime.running(name)]
            if held or remaining:
                self._active = bool(remaining)
                return TaskResult.failure("导航关闭未完成：" + "；".join(map(str, held + remaining)), remaining=remaining)
            self._active = False
            self._goal = None
            self.project = None
            self._started_at = None
            self.context.emit("task_stopped", {"task": type(self).__name__})
            message = "导航已关闭"
            if held:
                message += "，但端口仍被占用: " + ", ".join(held)
            return TaskResult.success(message, released_ports=held)

        return TaskResult.success(
            "已发送停车请求，等待控制反馈；需要重新规划才能再次执行",
            needs_replan=True,
        )

    @property
    def controller_mode(self) -> str:
        return self._controller_mode

    @property
    def goal(self) -> dict | None:
        return self._goal


class SpeedLimitTask:
    """运行时限速。参数下发到控制器，不改配置文件。"""

    MIN_SPEED = 0.05
    MAX_SPEED = 0.6

    def __init__(self, context: TaskContext):
        self.context = context

    def set(self, limit: float) -> TaskResult:
        if not (self.MIN_SPEED <= limit <= self.MAX_SPEED):
            return TaskResult.failure(
                f"限速应在 {self.MIN_SPEED}~{self.MAX_SPEED} m/s 之间，收到 {limit}")
        ok = self.context.publish_speed_limit(limit)
        if not ok:
            return TaskResult.failure("限速下发失败")
        return TaskResult.success("限速已更新", limit=limit)
