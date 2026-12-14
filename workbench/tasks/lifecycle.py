"""Authoritative browser-independent session and owned-service shutdown."""
from contextlib import contextmanager
from copy import deepcopy
import threading
import time
import uuid


class Lifecycle:
    COMMANDS = frozenset({
        'start', 'finish', 'localize', 'stop_localization', 'initialpose',
        'start_nav', 'nav_goal', 'nav_execute', 'nav_stop', 'nav_close',
    })

    def __init__(self, context, mapping, localize, navigate):
        self.context = context
        self.mapping, self.localize, self.navigate = mapping, localize, navigate
        self.command_lock = threading.RLock()
        self._lock = threading.Lock()
        self.server_id = uuid.uuid4().hex
        self.revision = 0
        self.sequence = 0
        self.transition = ''
        self.server_closing = False
        self.shutdown = {'state': 'idle', 'operation_id': '', 'step': '',
                         'closed': [], 'remaining': [], 'errors': [], 'warnings': []}
        self._thread = None
        self.cancel_processing = lambda: None

    @contextmanager
    def command(self, action):
        # Reject immediately instead of queuing an old click behind shutdown.
        with self._lock:
            if self.server_closing:
                raise ValueError('Web 后端正在退出，不能启动新任务')
            if self.shutdown['state'] == 'stopping':
                raise ValueError('正在结束导航，不能执行新的生命周期操作')
        with self.command_lock:
            with self._lock:
                if self.server_closing:
                    raise ValueError('Web 后端正在退出，不能启动新任务')
                if self.shutdown['state'] == 'stopping':
                    raise ValueError('正在结束导航，不能执行新的生命周期操作')
                if self.shutdown['state'] == 'failed' and action != 'nav_stop':
                    raise ValueError('上次关停未完成，请先重试结束导航')
                if action in ('start', 'localize', 'start_nav') and self.shutdown['state'] == 'completed':
                    self.shutdown = {'state': 'idle', 'operation_id': '', 'step': '',
                                     'closed': [], 'remaining': [], 'errors': [], 'warnings': []}
                self.transition = action
                self.revision += 1
            try:
                yield
            finally:
                with self._lock:
                    self.transition = ''
                    self.revision += 1

    def request_shutdown(self):
        with self._lock:
            if self.shutdown['state'] == 'stopping':
                return deepcopy(self.shutdown)
            if self.mapping.active or self.transition in ('start', 'finish'):
                raise ValueError('正在建图，请先正常结束录制并确认地图，再结束导航服务')
            if self.shutdown['state'] == 'completed' and not any(
                    self.context.runtime.running(name) for name in self.context.runtime.names()):
                return deepcopy(self.shutdown)
            self.shutdown = {'state': 'stopping', 'operation_id': uuid.uuid4().hex,
                             'step': '等待当前命令结束', 'closed': [], 'remaining': [],
                             'errors': [], 'warnings': [], 'motion_stop': {}}
            self.revision += 1
            self._thread = threading.Thread(target=self._shutdown_worker,
                                            name='navigation-shutdown', daemon=True)
            self._thread.start()
            return deepcopy(self.shutdown)

    def _update(self, **fields):
        with self._lock:
            self.shutdown.update(fields)
            self.revision += 1

    def _shutdown_worker(self):
        runtime = self.context.runtime
        errors, warnings, closed = [], [], []
        try:
            with self.command_lock:
                self._update(step='请求停车并禁用命令桥')
                try:
                    requested = self.context.publish_stop()
                except Exception as exc:
                    requested = False
                    warnings.append('停车请求异常: ' + str(exc))
                if not requested:
                    warnings.append('停车请求未完整发送，不能据此确认机器人已停止')
                bridge_disabled = controller_zero = False
                started = time.monotonic()
                while time.monotonic() - started < 0.6:
                    try:
                        snapshot = self.context.ros_snapshot()
                    except Exception as exc:
                        warnings.append('停止反馈读取失败: ' + str(exc))
                        break
                    bridge = snapshot.get('command_bridge') or {}
                    controller = snapshot.get('controller') or {}
                    bridge_disabled = bool(bridge.get('fresh') and bridge.get('enabled') is False)
                    try:
                        controller_zero = bool(controller.get('fresh') and
                                               controller.get('mode') in ('idle', 'blocked', 'finished') and
                                               abs(float(controller.get('vx', 1))) < .001 and
                                               abs(float(controller.get('wz', 1))) < .001)
                    except (ValueError, TypeError):
                        controller_zero = False
                    if bridge_disabled or controller_zero:
                        break
                    time.sleep(.05)
                motion = {'requested': bool(requested), 'bridge_disabled': bridge_disabled,
                          'controller_zero': controller_zero, 'physical_stop_confirmed': False}
                self._update(motion_stop=motion)
                if not bridge_disabled and not controller_zero:
                    warnings.append('未收到停止反馈；节点退出不等同于已验证机械静止，请检查机器人')
                self._update(step='取消未完成的地图处理任务')
                try:
                    self.cancel_processing()
                except Exception as exc:
                    errors.append('取消地图处理失败: ' + str(exc))
                owned = set(runtime.names())
                order = ['nav', 'bridge', 'localization', 'fastlio', 'livox', 'rosbridge']
                order += sorted(owned - set(order))
                for name in order:
                    if name not in owned:
                        continue
                    self._update(step='关闭 ' + name)
                    try:
                        held = runtime.stop(name)
                        messages = [str(item) for item in held]
                        (errors if runtime.running(name) else warnings).extend(messages)
                    except Exception as exc:
                        (errors if runtime.running(name) else warnings).append(name + ': ' + str(exc))
                    if not runtime.running(name):
                        closed.append(name)
                    self._update(closed=list(closed), errors=list(errors))
                remaining = [name for name in runtime.names() if runtime.running(name)]
                if not runtime.running('nav'):
                    self.navigate._active = False
                    self.navigate._executing = False
                    self.navigate._stopped = True
                    self.navigate._goal = None
                    self.navigate._started_at = None
                    self.navigate.project = None
                if not runtime.running('localization'):
                    self.localize._active = False
                    self.localize._started_at = None
                    self.localize.project = None
                if not remaining:
                    self.mapping._active = False
                    self.mapping._started_at = None
                    ros = self.context.ros
                    if ros is not None and hasattr(ros, 'clear_runtime'):
                        ros.clear_runtime()
                self._update(state='failed' if remaining or errors else 'completed',
                             step='关停未完成，可重试' if remaining or errors else '托管服务已关闭',
                             remaining=remaining, errors=errors, warnings=warnings)
        except Exception as exc:
            self._update(state='failed', step='关停失败，可重试',
                         errors=errors + [str(exc)], warnings=warnings)

    def observe(self, snapshot):
        runtime = self.context.runtime
        nav_alive = runtime.running('nav')
        loc_alive = runtime.running('localization')
        controller = snapshot.get('controller') or {}
        bridge = snapshot.get('command_bridge') or {}
        mode = controller.get('mode') if controller.get('fresh') else None
        if not nav_alive:
            execution = 'stopped'
        elif mode == 'finished':
            execution = 'finished'
        elif mode in ('track', 'rotate', 'manual'):
            execution = 'disabled' if bridge.get('fresh') and bridge.get('enabled') is False else 'moving'
        elif mode == 'waiting_segment' and self.navigate._executing:
            execution = 'waiting_segment'
        elif self.navigate._executing:
            motion = snapshot.get('motion_test') or {}
            execution = ('test_ended' if motion.get('configured') and not motion.get('active')
                         else 'requested' if mode else 'unknown')
        elif mode in ('idle', 'blocked'):
            execution = 'idle'
        else:
            execution = 'unknown'
        readiness = self.navigate.readiness(snapshot)
        if nav_alive and execution == 'unknown':
            readiness = {**readiness, 'ready': False,
                         'reasons': readiness['reasons'] + ['控制器状态未知，不能确认可执行']}
        project = None
        for task in (self.navigate, self.localize):
            if task.project is not None and (task.active or self.transition):
                project = task.project.summary()
                break
        with self._lock:
            self.sequence += 1
            shutting = self.shutdown['state'] == 'stopping'
            return {
                'schema_version': 1, 'server_id': self.server_id,
                'revision': self.revision, 'snapshot_sequence': self.sequence,
                'transition': 'server_exit' if self.server_closing else self.transition, 'project': project,
                'localization': {
                    'started': self.localize.active, 'process_running': loc_alive,
                    'state': 'ready' if loc_alive and (snapshot.get('localization') or {}).get('accepted')
                             else 'localizing' if loc_alive else 'failed' if self.localize.active else 'stopped',
                    'backend': getattr(self.localize, 'backend', 'open3d'),
                    'pose_id': getattr(self.localize, 'pose_id', ''),
                    'initial_pose': getattr(self.localize, 'initial_pose', {}),
                },
                'navigation': {
                    'started': self.navigate.active, 'process_running': nav_alive,
                    'plan': self.navigate.plan_status(snapshot, nav_alive=nav_alive, closing=shutting),
                    'state': 'stopping' if shutting else 'failed' if self.navigate.active and not nav_alive
                             else execution if nav_alive else 'stopped',
                    'execution_state': execution, 'execution_requested': self.navigate._executing,
                    'controller_mode': self.navigate.controller_mode, 'run_id': self.navigate.run_id,
                    'robot_radius': self.navigate.robot_radius if nav_alive else None,
                    'motion_test': deepcopy(snapshot.get('motion_test') or {}),
                    'goal': deepcopy(self.navigate.goal), 'goal_revision': self.navigate._goal_revision,
                    'stopped': self.navigate._stopped, 'readiness': readiness,
                },
                'resources_remaining': [name for name in runtime.names() if runtime.running(name)],
                'shutdown': deepcopy(self.shutdown),
            }
