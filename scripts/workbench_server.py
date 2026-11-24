#!/usr/bin/env python3
"""Local-only mapping workbench. Does not launch the robot command bridge."""
import argparse
import json
import math
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

from process_manager import (  # local module
    ManagedProcess, ProcessError, ProcessManager, pids_listening_on, wait_port_free,
)

WS = Path(__file__).resolve().parents[1]
MAPS = WS / 'maps'
WEB = WS / 'web/workbench'


class Workbench:
    def __init__(self):
        self.lock = threading.RLock()
        self.processes = {}
        self.mode = 'idle'
        self.pending = None
        self.error = ''
        self.cloud = {'points': [], 'frame': '', 'stamp': 0, 'count': 0}
        self.logs = MAPS / '.workbench/logs'
        self.logs.mkdir(parents=True, exist_ok=True)
        # Owns the child processes; guarantees the whole group dies on stop.
        self.procs = ProcessManager(cwd=WS, log_dir=self.logs)
        self.started = 0
        self.telemetry = dict(trajectory=[], pose=None, odom_stamp=0, cloud_hz=0)
        self.preview_cache = None
        self.initial_pose_request = None
        self.localization = dict(accepted=False, stamp=0, fitness=0)
        self.controller = dict()
        self.navigation = dict(started=False, path=[], goal=None, stamp=0)
        self.ros_commands = []
        self.manual_deadline = 0.0
        self.selected_map = ''
        self.ground = None
        self.result = ''
        self.demo = False
        pending = sorted((MAPS / '.workbench/pending').glob('*/scans.pcd'))
        if pending:
            self.pending = str(pending[0].relative_to(MAPS))
            self.mode = 'pending'

    def spawn(self, name, args):
        """Start a child in its own process group.

        Delegates to ProcessManager so that stop() can guarantee the whole
        group (ros2 launch spawns many nodes) is gone and its ports released.
        """
        proc = self.procs.spawn(name, args)
        self.processes[name] = proc.proc
        return proc

    def stop(self, name, *, expect_ports=()):
        """Stop a service and verify its ports were released."""
        try:
            report = self.procs.stop(name, expect_ports=expect_ports)
        finally:
            self.processes.pop(name, None)
        return report

    def safe_stop(self, *names):
        """Stop services without raising; used on failure/rollback paths so the
        original error is not masked by a secondary stop failure."""
        problems = []
        for name in names:
            try:
                self.stop(name)
            except Exception as exc:      # noqa: BLE001 - best effort cleanup
                problems.append(f'{name}: {exc}')
        return problems

    def relative_pcd(self, value):
        path = (MAPS / value).resolve()
        if not path.is_relative_to(MAPS.resolve()) or path.suffix.lower() != '.pcd' or not path.is_file():
            raise ValueError('请选择 maps 目录下已有的 PCD')
        return path

    def status(self):
        with self.lock:
            files = [str(p.relative_to(MAPS)) for p in MAPS.rglob('*.pcd')
                     if p.stat().st_size and '.workbench' not in p.parts]
            processes = {name: {'pid': p.pid, 'returncode': p.poll()}
                         for name, p in self.processes.items()}
            logs = {}
            for p in self.logs.glob('*.log'):
                with p.open('rb') as f:
                    f.seek(max(0, p.stat().st_size - 6000))
                    logs[p.stem] = f.read().decode(errors='replace')
            return dict(mode=self.mode, pending=self.pending, error=self.error,
                        files=sorted(files), processes=processes, logs=logs,
                        services=self.service_health(),
                        orphans=self.orphan_report(),
                        telemetry=self.telemetry, localization=self.localization,
                        controller=self.controller,
                        selected_map=self.selected_map, result=self.result, navigation=self.navigation,
                        cloud={k: v for k, v in self.cloud.items() if k != 'points'})

    def service_health(self):
        """Probe the configured bind address first, then loopback.

        Services may be bound to a LAN address only (GO2W_WEB_BIND), in which
        case connecting to 127.0.0.1 falsely reports them as closed.
        """
        import socket
        bind = os.environ.get('GO2W_WEB_BIND', '127.0.0.1')
        hosts = [bind] if bind not in ('0.0.0.0', '') else ['127.0.0.1']
        if bind not in ('0.0.0.0', '127.0.0.1', ''):
            hosts.append('127.0.0.1')
        health = {}
        for port, label in ((8081, 'nav_web'), (8090, 'workbench'), (9090, 'rosbridge')):
            state = 'closed'
            for host in hosts:
                try:
                    with socket.create_connection((host, port), timeout=.3):
                        state = 'listening@' + host
                        break
                except OSError:
                    continue
            health[label] = state
            if state == 'closed':
                # Port free: nothing untracked is holding it.
                continue
            holders = pids_listening_on(port)
            tracked = {p.proc.pid for p in (self.procs.get(n) for n in self.procs.names()) if p}
            # The workbench's own HTTP server holds 8090; never report it.
            tracked.add(os.getpid())
            orphans = [h for h in holders if h not in tracked]
            if orphans:
                health[label + '_orphans'] = orphans
        return health

    def orphan_report(self):
        """Untracked processes that look like ours (left over from crashes)."""
        return self.procs.adopt_orphans([
            'no_cache_http_server', 'rosbridge_websocket', 'jie_path_node',
            'd1_controller', 'scan_planner_node', 'closed_loop_controller',
            'tf_to_odometry_node', 'path_relay_node', 'map_package_manager',
            'octomap_to_occupied_markers', 'live_ros_driver',
            'fastlio_mapping', 'global_localization', 'transform_fusion',
            'go2w_cmd_bridge', 'open3d_loc_node', 'workbench_navigation',
        ])

    def action(self, action, data):
        with self.lock:
            if action == 'start':
                if self.demo:
                    raise ValueError('--no-ros 为页面测试模式，禁止启动硬件进程')
                if self.mode != 'idle':
                    raise ValueError('请先完成当前任务或保存/丢弃待定地图')
                # Refuse duplicate FAST-LIO/driver instances, including externally started ones.
                for executable in ('fastlio_mapping', 'livox_ros_driver2_node'):
                    result = subprocess.run(['pgrep', '-f', executable], capture_output=True)
                    if result.returncode == 0:
                        raise ValueError(f'检测到已有 {executable}，请先正常关闭')
                import yaml
                config = yaml.safe_load((WS / 'src/FAST_LIO_ROS2/config/mid360_nuc_mapping.yaml').read_text())
                params = config['/**']['ros__parameters']
                params['pcd_save']['pcd_save_en'] = True
                params['pcd_save']['interval'] = -1
                temp = MAPS / '.workbench/mapping.yaml'
                temp.write_text(yaml.safe_dump(config))
                (WS / 'src/FAST_LIO_ROS2/PCD').mkdir(exist_ok=True)
                self.cloud = dict(points=[], frame='', stamp=0, count=0)
                self.telemetry = dict(trajectory=[], pose=None, odom_stamp=0, cloud_hz=0)
                self.error = ''
                self.started = time.time()
                try:
                    self.spawn('livox', ['ros2', 'launch', 'livox_ros_driver2', 'msg_MID360s_launch.py'])
                    # Run directly: ros2 launch otherwise escalates shutdown after
                    # a short timeout, potentially interrupting large PCD writes.
                    self.spawn('fastlio', ['ros2', 'run', 'fast_lio', 'fastlio_mapping',
                                          '--ros-args', '--params-file', str(temp)])
                except Exception:
                    self.stop('livox')
                    raise
                self.mode = 'mapping'
            elif action == 'finish':
                if self.mode != 'mapping':
                    raise ValueError('当前未建图')
                self.mode = 'stopping'
                threading.Thread(target=self.finish, daemon=True).start()
            elif action in ('keep', 'discard'):
                if self.mode != 'pending' or not self.pending:
                    raise ValueError('没有待确认的地图')
                path = MAPS / self.pending
                if action == 'keep':
                    target = MAPS / ('fastlio_' + path.parent.name)
                    if target.exists():
                        raise ValueError('归档目录已存在')
                    shutil.move(str(path.parent), target)
                else:
                    shutil.rmtree(path.parent)
                remaining = sorted((MAPS / '.workbench/pending').glob('*/scans.pcd'))
                self.pending = str(remaining[0].relative_to(MAPS)) if remaining else None
                self.mode = 'pending' if remaining else 'idle'
            elif action == 'package':
                if self.demo or self.mode != 'idle':
                    raise ValueError('请结束当前任务；测试模式不允许生成地图包')
                source = self.relative_pcd(data.get('file', ''))
                resolution = float(data.get('resolution', .3))
                radius = float(data.get('radius', .55))
                if not .1 <= resolution <= .5 or not .2 <= radius <= 1.5:
                    raise ValueError('分辨率范围 0.1–0.5m，半径范围 0.2–1.5m')
                self.mode = 'processing'
                self.error = ''
                self.result = ''
                def build_package():
                    try:
                        before = set(MAPS.glob('bundle_*'))
                        self.spawn('package', ['python3', str(WS/'scripts/workbench_package.py'),
                            str(source), '--resolution', str(resolution), '--radius', str(radius),
                            '--nav-height', str(data.get('nav_height', 1.5)),
                            '--domain', '72' if os.environ.get('ROS_DOMAIN_ID') == '71' else '71'])
                        if self.processes['package'].wait() != 0:
                            raise RuntimeError('地图包生成失败，请检查 package 日志和 bundle 目录日志')
                        created = [p for p in set(MAPS.glob('bundle_*'))-before if (p/'bundle.json').exists()]
                        if created:
                            self.result = str(sorted(created)[-1].relative_to(MAPS))
                    except Exception as exc:
                        self.error = str(exc)
                    finally:
                        self.mode = 'idle'
                threading.Thread(target=build_package, daemon=True).start()
            elif action == 'level':
                if self.demo or self.mode != 'idle':
                    raise ValueError('当前任务未结束，或处于页面测试模式')
                source = self.relative_pcd(data.get('file', ''))
                ground = self.ground
                if not ground or ground['key'] != (str(source), source.stat().st_mtime_ns):
                    raise ValueError('请重新识别当前文件的地面候选')
                index = int(data.get('candidate', -1))
                if not 0 <= index < len(ground['candidates']):
                    raise ValueError('无效地面候选')
                self.mode = 'processing'
                self.error = ''
                self.result = ''
                def apply_level():
                    try:
                        from workbench_ground import level
                        self.result = level(source, ground['candidates'][index], MAPS)
                    except Exception as exc:
                        self.error = str(exc)
                    finally:
                        self.mode = 'idle'
                threading.Thread(target=apply_level, daemon=True).start()
            elif action == 'start_nav':
                if self.demo or self.mode != 'localizing':
                    raise ValueError('先启动配套地图的定位')
                if self.navigation['started']:
                    raise ValueError('导航软件已启动')
                source = self.relative_pcd(self.selected_map)
                import hashlib
                manifest = json.loads(source.with_name('bundle.json').read_text())
                with source.open('rb') as f:
                    digest = hashlib.file_digest(f, 'sha256').hexdigest()
                if digest != manifest['localization_sha256']:
                    raise ValueError('定位图已修改，与配套包不一致')
                package = source.parent / manifest['navigation_package']
                if not package.resolve().is_relative_to(source.parent.resolve()):
                    raise ValueError('无效地图包路径')
                for file in ('meta.yaml', 'layers.npz', 'octomap_msg.npz'):
                    if not (package/file).is_file():
                        raise ValueError('地图包不完整')
                from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
                try:
                    get_package_share_directory('rosbridge_server')
                except PackageNotFoundError:
                    raise ValueError('缺少网页通信依赖，请安装：sudo apt install ros-' +
                                     os.environ.get('ROS_DISTRO', 'jazzy') + '-rosbridge-server')
                # Ports may still be held by a previous stack that was stopped
                # but not fully reaped. Wait briefly before failing, and report
                # which PID holds the port so the user can clean it up.
                bind_host = os.environ.get('GO2W_WEB_BIND', '127.0.0.1')
                busy = []
                for port in (8081, 9090):
                    with socket.socket() as probe:
                        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                        try:
                            probe.bind((bind_host, port))
                        except OSError:
                            if not wait_port_free(port, timeout=6.0, host=bind_host):
                                holders = pids_listening_on(port)
                                busy.append((port, holders))
                if busy:
                    detail = '；'.join(
                        f'端口 {p} 被 pid {h} 占用' if h else f'端口 {p} 被占用'
                        for p, h in busy)
                    raise ValueError(
                        detail + '。请先停止旧导航：工作台「停止所有服务」，'
                        '或 kill -9 ' + ' '.join(
                            str(pid) for _, hs in busy for pid in hs))
                try:
                    self.spawn('navigation', ['ros2', 'launch', str(WS/'scripts/workbench_navigation.launch.py'),
                        f'package_path:={package}', f"radius:={manifest['robot_radius']}", 'launch_web:=true', 'web_bind:='+os.environ.get('GO2W_WEB_BIND', '127.0.0.1'),
                        'rosbridge_bind:='+os.environ.get('GO2W_WEB_BIND', '127.0.0.1'),
                        'controller_mode:=' + (
                            data.get('controller_mode')
                            if data.get('controller_mode') in ('unified', 'unified_scan', 'd1', 'scan')
                            else 'unified')])
                    deadline = time.monotonic() + 30
                    while True:
                        if self.processes['navigation'].poll() is not None:
                            raise RuntimeError('导航启动失败，请检查 navigation 日志')
                        try:
                            for port in (8081, 9090):
                                with socket.create_connection((os.environ.get('GO2W_WEB_BIND', '127.0.0.1') if os.environ.get('GO2W_WEB_BIND', '127.0.0.1') != '0.0.0.0' else '127.0.0.1', port), timeout=.3):
                                    pass
                            break
                        except OSError:
                            if time.monotonic() >= deadline:
                                raise RuntimeError('导航网页或 rosbridge 启动超时，请检查 navigation 日志')
                            time.sleep(.2)
                    self.spawn('cmd_bridge', ['ros2', 'run', 'go2w_cmd_bridge', 'go2w_cmd_bridge', '--ros-args',
                        '-p', 'network_interface:=enp2s0', '-p', 'start_enabled:=false',
                        '-p', 'cmd_timeout:=0.5', '-p', 'send_stopmove_on_disable:=true',
                        '-p', 'max_vx:=0.7', '-p', 'max_vy:=0.5', '-p', 'max_vyaw:=0.9'])
                except Exception:
                    self.safe_stop('cmd_bridge', 'navigation')
                    raise
                self.navigation = dict(started=True, path=[], goal=None, stamp=0)
            elif action == 'nav_goal':
                if self.navigation.get('manual'):
                    raise ValueError('请先停止手动控制，再规划路径')
                if not self.navigation['started'] or self.mode != 'localizing':
                    raise ValueError('请先启动导航软件')
                values = [float(data.get(k, 0)) for k in ('x', 'y', 'z', 'yaw')]
                if not all(math.isfinite(v) for v in values):
                    raise ValueError('目标位姿必须为有限数值')
                if not self.localization.get('accepted') or time.time()-self.localization.get('stamp', 0)>5:
                    raise ValueError('请先取得有效定位')
                self.navigation.update(path=[], goal=values, stamp=0)
                self.ros_commands.append(('goal', values))
            elif action == 'manual_enable':
                if not self.navigation['started'] or self.mode != 'localizing':
                    raise ValueError('请先启动定位与配套导航软件')
                if self.processes.get('cmd_bridge') is None or self.processes['cmd_bridge'].poll() is not None:
                    raise ValueError('机器人指令桥未运行')
                self.manual_deadline = time.monotonic() + 3.0
                self.navigation['manual'] = True
                self.navigation['path'] = []
                self.ros_commands.append(('manual', None))
            elif action == 'manual_keepalive':
                if not self.navigation.get('manual') or time.monotonic() >= self.manual_deadline:
                    raise ValueError('手动授权已过期，请重新确认开启')
                self.manual_deadline = time.monotonic() + 3.0
            elif action == 'nav_execute':
                if self.navigation.get('manual'):
                    raise ValueError('请先停止手动控制，再重新规划自主路径')
                if not self.navigation['started'] or not self.navigation['path']:
                    raise ValueError('请先规划出路径')
                if not self.localization.get('accepted') or time.time()-self.localization.get('stamp',0)>5:
                    raise ValueError('定位未接受或已过期')
                self.ros_commands.append(('execute', None))
            elif action == 'nav_stop':
                self.manual_deadline = 0.0
                self.navigation['manual'] = False
                self.ros_commands.append(('stop', None))
            elif action == 'shutdown_navigation':
                if not self.navigation['started']:
                    raise ValueError('导航软件未启动')
                self.ros_commands.append(('stop', None))
                for name in ('cmd_bridge', 'navigation'):
                    self.stop(name)
                self.navigation = dict(started=False, path=[], goal=None, stamp=0)
            elif action == 'kill_all_services':
                self.ros_commands.append(('stop', None))
                stopped = []
                for name in list(self.processes):
                    self.stop(name)
                    stopped.append(name)
                self.navigation = dict(started=False, path=[], goal=None, stamp=0)
                self.localization = dict(accepted=False, stamp=0, fitness=0)
                self.mode = 'idle'
                self.initial_pose_request = None
                self.result = '已停止服务：' + (', '.join(stopped) if stopped else '无')
            elif action == 'localize':
                if self.demo or self.mode != 'idle':
                    raise ValueError('请先结束当前任务；测试模式禁止启动定位')
                import importlib.util
                missing = [name for name in ('scipy', 'sensor_msgs_py', 'open3d')
                           if importlib.util.find_spec(name) is None]
                if missing:
                    raise ValueError('定位依赖缺失：' + ', '.join(missing) + '；请安装后重启工作台')
                source = self.relative_pcd(data.get('file', ''))
                self.telemetry = dict(trajectory=[], pose=None, odom_stamp=0, cloud_hz=0)
                self.cloud = dict(points=[], frame='', stamp=0, count=0)
                self.selected_map = str(source.relative_to(MAPS))
                if source.stat().st_size > 2_000_000_000:
                    raise ValueError('定位 PCD 超过 2GB，先下采样后再用于定位')
                self.localization = dict(accepted=False, stamp=0, fitness=0)
                self.error = ''
                import yaml
                config = yaml.safe_load((WS / 'src/FAST_LIO_ROS2/config/mid360_nuc_mapping.yaml').read_text())
                config['/**']['ros__parameters']['pcd_save']['pcd_save_en'] = False
                temp = MAPS / '.workbench/localization_lio.yaml'
                temp.write_text(yaml.safe_dump(config))
                if any(subprocess.run(['pgrep', '-f', name], capture_output=True).returncode == 0
                       for name in ('fastlio_mapping', 'livox_ros_driver2_node', 'global_localization.py')):
                    raise ValueError('检测到已有 FAST-LIO，请先关闭')
                try:
                    self.spawn('livox', ['ros2', 'launch', 'livox_ros_driver2', 'msg_MID360s_launch.py'])
                    self.spawn('fastlio', ['ros2', 'run', 'fast_lio', 'fastlio_mapping', '--ros-args', '--params-file', str(temp)])
                    # 定位后端可选：
                    #   open3d（默认）= C++ Open3D 多尺度 ICP，2 Hz，带卡尔曼平滑
                    #   python        = 原 FAST_LIO_LOCALIZATION2 脚本
                    backend = str(data.get('localization_backend') or 'open3d').lower()
                    if backend not in ('open3d', 'python'):
                        raise ValueError('localization_backend 只支持 open3d 或 python')
                    if backend == 'open3d':
                        self.spawn('localization', ['ros2', 'run', 'open3d_loc', 'open3d_loc_node',
                            '--ros-args',
                            '-p', f'map_path:={source}',
                            '-p', 'odometry_topic:=/Odometry',
                            '-p', 'scan_topic:=/cloud_registered',
                            '-p', 'map_frame:=map',
                            '-p', 'odom_frame:=camera_init',
                            '-p', 'loc_period:=1.0',
                            '-p', 'voxel_size:=0.3',
                            '-p', 'threshold_fitness_init:=0.6',
                            '-p', 'threshold_fitness:=0.8'])
                    else:
                        self.spawn('localization', ['python3', str(WS / 'src/FAST_LIO_LOCALIZATION2/fast_lio_localization/global_localization.py'),
                                                   '--ros-args', '-p', f'pcd_map_path:={source}', '-p', 'automatic_initialization:=false'])
                    self.spawn('fusion', ['python3', str(WS/'src/FAST_LIO_LOCALIZATION2/fast_lio_localization/transform_fusion.py')])
                except Exception:
                    self.safe_stop('fusion', 'localization', 'fastlio', 'livox')
                    raise
                self.mode = 'localizing'
            elif action == 'initialpose':
                if self.mode != 'localizing' or not self.telemetry['pose'] or time.time()-self.telemetry['odom_stamp'] > 2:
                    raise ValueError('请启动定位并等待实时里程计')
                values = [float(data.get(k, 0)) for k in ('x', 'y', 'z', 'yaw')]
                if not all(math.isfinite(v) for v in values):
                    raise ValueError('位姿必须是有限数值')
                self.initial_pose_request = values
                self.localization = dict(accepted=False, stamp=0, fitness=0)
            elif action == 'stop_localization':
                if self.mode != 'localizing':
                    raise ValueError('当前未启动定位')
                self.ros_commands.append(('stop', None))
                for name in ('cmd_bridge', 'navigation', 'fusion', 'localization', 'fastlio', 'livox'):
                    self.stop(name)
                self.navigation = dict(started=False, path=[], goal=None, stamp=0)
                self.mode = 'idle'
                self.initial_pose_request = None
                self.localization = dict(accepted=False, stamp=0, fitness=0)
            elif action == 'process':
                if self.demo:
                    raise ValueError('--no-ros 为页面测试模式，禁止处理地图')
                if self.mode != 'idle':
                    raise ValueError('请先结束当前任务')
                source = self.relative_pcd(data.get('file', ''))
                voxel = float(data.get('voxel', 0.05))
                if not math.isfinite(voxel) or not 0.01 <= voxel <= 1:
                    raise ValueError('下采样尺寸应为 0.01–1 米')
                self.mode = 'processing'
                self.error = ''
                self.pending = None
                threading.Thread(target=self.process, args=(source, voxel), daemon=True).start()
            else:
                raise ValueError('未知操作')

    def finish(self):
        try:
            self.stop('fastlio')
            source = WS / 'src/FAST_LIO_ROS2/PCD/scans.pcd'
            if not source.is_file() or source.stat().st_mtime < self.started or source.stat().st_size == 0:
                raise RuntimeError('未生成本次 PCD，请检查雷达数据和 FAST-LIO 日志')
            target = MAPS / '.workbench/pending' / time.strftime('%Y%m%d_%H%M%S') / 'scans.pcd'
            target.parent.mkdir(parents=True)
            shutil.copy2(source, target)
            with self.lock:
                self.pending = str(target.relative_to(MAPS))
                self.mode = 'pending'
        except Exception as exc:
            with self.lock:
                self.error = str(exc)
                self.mode = 'idle' if 'fastlio' not in self.processes else 'mapping'
        finally:
            try:
                self.stop('livox')
            except Exception as exc:
                self.error = str(exc)

    def process(self, source, voxel):
        try:
            self.spawn('processing', ['python3', str(WS / 'scripts/workbench_process.py'),
                                       str(source), str(voxel)])
            if self.processes['processing'].wait() != 0:
                raise RuntimeError('PCD 处理失败，请查看 processing 日志')
        except Exception as exc:
            self.error = str(exc)
        finally:
            with self.lock:
                self.mode = 'idle'


def ros_cloud(state):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from nav_msgs.msg import Odometry, Path as RosPath
    from geometry_msgs.msg import PoseWithCovarianceStamped, PointStamped, PoseStamped
    from std_msgs.msg import String, Bool
    from scipy.spatial.transform import Rotation
    import numpy as np
    from sensor_msgs_py import point_cloud2
    rclpy.init()
    node = rclpy.create_node('go2w_workbench_cloud')
    last = 0
    goal_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    start_pub = node.create_publisher(PointStamped, '/start_point', goal_qos)
    goal_pub = node.create_publisher(PoseStamped, '/goal_pose', goal_qos)
    goal_point_pub = node.create_publisher(PointStamped, '/goal_point', goal_qos)
    execute_pub = node.create_publisher(Bool, '/start_navigation', 10)
    stop_pub = node.create_publisher(Bool, '/stop_navigation', 10)
    enable_pub = node.create_publisher(Bool, '/go2w_cmd_enable', 10)
    heartbeat_pub = node.create_publisher(Bool, '/go2w_control_heartbeat', 10)
    validity_pub = node.create_publisher(Bool, '/navigation/localization_valid', 10)
    # Debounced localization gate: a single rejected ICP frame must not abort
    # motion. Validity drops only after several consecutive rejections, and the
    # last accepted transform keeps being usable within a grace window.
    validity_state = {'last_accepted': 0.0, 'failures': 0, 'valid': False}

    def publish_validity():
        now = time.time()
        with state.lock:
            loc = state.localization.copy()
            odom_ok = 0 <= now - state.telemetry.get('odom_stamp', 0) < 2
            localizing = state.mode == 'localizing'
        if localizing and loc.get('accepted') and 0 <= now - loc.get('stamp', 0) < 3:
            validity_state['last_accepted'] = now
            validity_state['failures'] = 0
        elif localizing and loc.get('stamp', 0) > 0:
            validity_state['failures'] += 1
        else:
            validity_state['failures'] += 1
        # 3 consecutive rejections (about 0.3 s at 10 Hz) or 2 s without a good
        # match both invalidate; otherwise keep the last good match alive.
        stale = now - validity_state['last_accepted'] > 2.0
        valid = (localizing and odom_ok and not stale
                 and validity_state['failures'] < 3)
        validity_state['valid'] = bool(valid)
        validity_pub.publish(Bool(data=bool(valid)))
    node.create_timer(.1, publish_validity)
    workbench_auto_authorized = False
    def nav_commands():
        nonlocal workbench_auto_authorized
        with state.lock:
            commands = state.ros_commands[:]
            state.ros_commands.clear()
            if state.navigation.get('manual') and time.monotonic() >= state.manual_deadline:
                state.navigation['manual'] = False
                commands = [('stop', None)]
                state.error = '手动控制授权超时，已请求停止并禁用桥' 
            pose = state.telemetry['pose']
            loc = state.localization.copy()
        for command, values in commands:
            if command == 'stop':
                workbench_auto_authorized = False
                stop_pub.publish(Bool(data=True))
                enable_pub.publish(Bool(data=False))
            elif command == 'manual':
                workbench_auto_authorized = False
                stop_pub.publish(Bool(data=True))
                enable_pub.publish(Bool(data=True))
            elif command == 'execute':
                workbench_auto_authorized = True
                heartbeat_pub.publish(Bool(data=True))
                enable_pub.publish(Bool(data=True))
                execute_pub.publish(Bool(data=True))
            elif command == 'goal':
                workbench_auto_authorized = False
                stop_pub.publish(Bool(data=True))
                enable_pub.publish(Bool(data=False))
                if not pose or not loc.get('transform'):
                    state.error = '无法获取地图下的当前位姿'
                    continue
                transform = np.asarray(loc['transform'])
                xyz = (transform @ np.array([*pose['position'], 1]))[:3]
                start = PointStamped()
                start.header.frame_id = 'map'
                start.header.stamp = node.get_clock().now().to_msg()
                start.point.x, start.point.y, start.point.z = map(float, xyz)
                goal = PoseStamped()
                goal.header = start.header
                goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = values[:3]
                q = Rotation.from_euler('z', values[3], degrees=True).as_quat()
                goal.pose.orientation.x, goal.pose.orientation.y, goal.pose.orientation.z, goal.pose.orientation.w = map(float,q)
                target = PointStamped()
                target.header = goal.header
                target.point.x, target.point.y, target.point.z = values[:3]
                start_pub.publish(start)
                goal_point_pub.publish(target)
                goal_pub.publish(goal)
        if workbench_auto_authorized:
            if not loc.get('accepted') or time.time() - loc.get('stamp', 0) > 5:
                workbench_auto_authorized = False
                stop_pub.publish(Bool(data=True))
                enable_pub.publish(Bool(data=False))
                state.error = '定位状态失效，已请求停止并禁用桥'
            else:
                heartbeat_pub.publish(Bool(data=True))
        elif state.navigation.get('manual'):
            heartbeat_pub.publish(Bool(data=True))
    def planned_path(msg):
        with state.lock:
            if state.navigation['started'] and state.navigation['goal'] is not None:
                state.navigation.update(path=[[p.pose.position.x,p.pose.position.y,p.pose.position.z] for p in msg.poses], stamp=time.time())
    # Volatile subscription avoids executing a latched path from a previous session.
    node.create_subscription(RosPath, '/planned_path', planned_path, 10)
    node.create_timer(.1, nav_commands)
    initial_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

    def initial_pose():
        with state.lock:
            request = state.initial_pose_request
            pose = state.telemetry['pose']
            state.initial_pose_request = None
        if request is None or pose is None:
            return
        from scipy.spatial.transform import Rotation
        x, y, z, yaw = request
        desired = np.eye(4)
        desired[:3, :3] = Rotation.from_euler('z', yaw, degrees=True).as_matrix()
        desired[:3, 3] = [x, y, z]
        odom = np.eye(4)
        odom[:3, :3] = Rotation.from_quat(pose['quaternion']).as_matrix()
        odom[:3, 3] = pose['position']
        # The existing localization node consumes map<-odom, not map<-body.
        correction = desired @ np.linalg.inv(odom)
        q = Rotation.from_matrix(correction[:3, :3]).as_quat()
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = map(float, correction[:3,3])
        msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = map(float, q)
        initial_pub.publish(msg)

    def localization_status(msg):
        try:
            with state.lock:
                state.localization = json.loads(msg.data)
        except (ValueError, TypeError):
            pass
    node.create_subscription(String, '/workbench/localization_status', localization_status, 10)

    def controller_status(msg):
        # Unified controller reports why it is (not) moving; surfaced in the UI.
        try:
            with state.lock:
                state.controller = json.loads(msg.data)
        except (ValueError, AttributeError):
            pass
    node.create_subscription(String, '/controller/status', controller_status, 10)
    node.create_timer(0.1, initial_pose)

    def receive(msg):
        nonlocal last
        now = time.time()
        if now - last < 0.3:
            return
        elapsed = now - last if last else 0
        last = now
        points = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        step = max(1, math.ceil(len(points) / 6000))
        sampled = points[::step]
        import numpy as np
        sampled = sampled[np.isfinite(sampled).all(axis=1)]
        with state.lock:
            state.cloud = dict(points=sampled.tolist(), count=len(points), frame=msg.header.frame_id, stamp=now)
            state.telemetry['cloud_hz'] = round(1 / elapsed, 1) if elapsed else 0

    def odometry(msg):
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
        xyz = [p.x, p.y, p.z]
        values = xyz + [q.x, q.y, q.z, q.w, v.x, v.y, v.z]
        if not all(math.isfinite(n) for n in values):
            return
        with state.lock:
            trajectory = state.telemetry['trajectory']
            if not trajectory or sum((a-b)**2 for a,b in zip(xyz, trajectory[-1])) > 0.0025:
                trajectory.append(xyz)
                if len(trajectory) > 5000:
                    del trajectory[0]
            state.telemetry.update(pose=dict(position=xyz, quaternion=[q.x,q.y,q.z,q.w],
                                            speed=math.sqrt(v.x**2+v.y**2+v.z**2),
                                            frame=msg.header.frame_id), odom_stamp=time.time())

    node.create_subscription(Odometry, '/Odometry', odometry, qos_profile_sensor_data)
    node.create_subscription(PointCloud2, '/cloud_registered', receive, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _local_ipv4_addresses():
    """本机所有非回环 IPv4 地址，不依赖第三方库。"""
    addrs = set()
    try:
        import subprocess
        out = subprocess.run(['ip', '-br', '-4', 'addr', 'show', 'scope', 'global'],
                             capture_output=True, text=True, timeout=2)
        for line in out.stdout.splitlines():
            parts = line.split()
            for token in parts[2:]:
                if '/' in token:
                    addrs.add(token.split('/')[0])
    except Exception:
        pass
    return addrs


class Handler(BaseHTTPRequestHandler):
    # 允许访问的 Host 白名单；由 --bind 决定：
    #   绑定 127.0.0.1        → 只允许本机访问（默认，最安全）
    #   绑定 0.0.0.0 或具体网卡 → 允许局域网地址访问（手机可用）
    allowed_hosts = {'localhost', '127.0.0.1'}

    def local_host(self):
        host = urlparse('http://' + self.headers.get('Host', '')).hostname
        return bool(host) and host in self.allowed_hosts

    @staticmethod
    def build_allowed_hosts(bind_addr):
        hosts = {'localhost', '127.0.0.1', '::1'}
        if bind_addr in ('0.0.0.0', '::', ''):
            for addr in _local_ipv4_addresses():
                hosts.add(addr)
        else:
            hosts.add(bind_addr)
        return hosts

    def reply(self, code, payload):
        raw = json.dumps(payload, ensure_ascii=False, allow_nan=False).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(raw)

    def _static_file(self):
        """解析静态文件路径，返回 (path_obj, root_obj) 或 (None, None)。"""
        path = urlparse(self.path).path
        if path.startswith('/vendor/'):
            root = WS / 'src/jie_3d_nav/jie_octomap/web/vendor'
            file = WS / 'src/jie_3d_nav/jie_octomap/web' / path.lstrip('/')
        else:
            root = WEB
            file = WEB / ('index.html' if path == '/' else path.lstrip('/'))
        return file, root

    def _send_static_head(self, file):
        import mimetypes
        self.send_response(200)
        self.send_header('Content-Type', mimetypes.guess_type(file)[0] or 'application/octet-stream')
        self.send_header('Content-Length', str(file.stat().st_size))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()

    def do_HEAD(self):
        """部分手机浏览器/预取使用 HEAD，缺省实现会返回 501。"""
        if not self.local_host():
            self.send_response(403)
            self.end_headers()
            return
        path = urlparse(self.path).path
        if path.startswith('/api/'):
            self.send_response(200)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            return
        file, root = self._static_file()
        if not file.resolve().is_relative_to(root.resolve()) or not file.is_file():
            self.send_response(404)
            self.end_headers()
            return
        self._send_static_head(file)

    def do_OPTIONS(self):
        """跨域预检：允许同源请求，避免手机端因预检失败而 501。"""
        self.send_response(204)
        self.send_header('Access-Control-Allow-Methods', 'GET, HEAD, POST, OPTIONS')
        self.send_header('Access-Control-Allow-Headers', 'Content-Type')
        self.end_headers()

    def do_GET(self):
        if not self.local_host():
            host = urlparse('http://' + self.headers.get('Host', '')).hostname
            return self.reply(403, {'error': f'拒绝访问：{host} 不在允许列表；'
                                             '请用启动时打印的局域网地址访问'})
        path = urlparse(self.path).path
        if path == '/api/status':
            return self.reply(200, self.server.state.status())
        if path == '/api/layers':
            try:
                from urllib.parse import parse_qs
                import numpy as np
                source = self.server.state.relative_pcd(parse_qs(urlparse(self.path).query).get('file', [''])[0])
                root = source.parent
                if source.name != 'localization.pcd' or not (root/'bundle.json').is_file():
                    raise ValueError('请选中已生成 bundle 中的 localization.pcd')
                layers = {}
                with np.load(root/'navigation/layers.npz', allow_pickle=False) as data:
                    for name in ('preblocked', 'traversable', 'risk'):
                        points = data[name+'_points'].reshape(-1, 3)
                        layers[name] = dict(count=len(points), points=points[::max(1, math.ceil(len(points)/50000))].tolist())
                with np.load(root/'occupied_preview.npz', allow_pickle=False) as data:
                    points = data['points'].reshape(-1,3)
                    layers['occupied'] = dict(count=len(points), points=points[::max(1, math.ceil(len(points)/50000))].tolist())
                return self.reply(200, dict(layers=layers, metadata=json.loads((root/'bundle.json').read_text())))
            except Exception as exc:
                return self.reply(400, {'error': str(exc)})
        if path == '/api/ground':
            try:
                from urllib.parse import parse_qs
                from workbench_ground import propose
                if self.server.state.mode != 'idle':
                    raise ValueError('请先结束当前任务')
                source = self.server.state.relative_pcd(parse_qs(urlparse(self.path).query).get('file', [''])[0])
                key = (str(source), source.stat().st_mtime_ns)
                candidates = propose(source)
                self.server.state.ground = dict(key=key, candidates=candidates)
                return self.reply(200, {'candidates': candidates})
            except Exception as exc:
                return self.reply(400, {'error': str(exc)})
        if path == '/api/preview':
            try:
                from urllib.parse import parse_qs
                value = parse_qs(urlparse(self.path).query).get('file', [''])[0]
                source = self.server.state.relative_pcd(value)
                key = (str(source), source.stat().st_mtime_ns)
                cached = self.server.state.preview_cache
                if cached and cached[0] == key:
                    return self.reply(200, cached[1])
                import open3d as o3d
                import numpy as np
                cloud = o3d.io.read_point_cloud(str(source))
                points = np.asarray(cloud.points)
                points = points[np.isfinite(points).all(axis=1)]
                if not len(points):
                    raise ValueError('点云为空')
                result = dict(points=points[::max(1, math.ceil(len(points)/100000))].tolist(),
                              count=len(points), min=points.min(axis=0).tolist(),
                              max=points.max(axis=0).tolist(), file=value)
                self.server.state.preview_cache = (key, result)
                return self.reply(200, result)
            except Exception as exc:
                return self.reply(400, {'error': str(exc)})
        if path == '/api/cloud':
            with self.server.state.lock:
                cloud = self.server.state.cloud
            return self.reply(200, cloud)
        file, root = self._static_file()
        if not file.resolve().is_relative_to(root.resolve()) or not file.is_file():
            return self.reply(404, {'error': 'not found'})
        import mimetypes
        self.send_response(200)
        self.send_header('Content-Type', mimetypes.guess_type(file)[0] or 'application/octet-stream')
        self.send_header('Content-Length', str(file.stat().st_size))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(file.read_bytes())

    def do_POST(self):
        # Local-only API: reject browser cross-origin requests and non-JSON forms.
        origin = self.headers.get('Origin')
        if not self.local_host() or (origin and origin != 'http://' + self.headers.get('Host', '')) or not self.headers.get('Content-Type', '').startswith('application/json'):
            return self.reply(403, {'error': '仅允许同源 JSON 请求'})
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if not 0 < size <= 4096:
                raise ValueError('无效请求长度')
            data = json.loads(self.rfile.read(size))
            if urlparse(self.path).path != '/api/action':
                return self.reply(404, {'error': 'not found'})
            self.server.state.action(data.get('action'), data)
            self.reply(200, {'ok': True})
        except Exception as exc:
            self.reply(400, {'error': str(exc)})

    def log_message(self, *_):
        pass


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=8090)
    parser.add_argument('--bind', default=os.environ.get('GO2W_WORKBENCH_BIND', '127.0.0.1'),
                        help='工作台监听地址；设为 0.0.0.0 可让手机访问（仅限可信网络）')
    parser.add_argument('--no-ros', action='store_true', help='仅测试网页，不订阅点云')
    args = parser.parse_args()
    state = Workbench()
    state.demo = args.no_ros
    if not args.no_ros:
        def subscribe():
            try:
                ros_cloud(state)
            except Exception as exc:
                state.error = f'点云订阅失败: {exc}'
        threading.Thread(target=subscribe, daemon=True).start()
    Handler.allowed_hosts = Handler.build_allowed_hosts(args.bind)
    server = ThreadingHTTPServer((args.bind, args.port), Handler)
    if args.bind not in ('127.0.0.1', 'localhost'):
        print(f'[workbench] 工作台监听 {args.bind}:{args.port}（可从局域网访问，'
              '注意无认证，仅限可信网络）', flush=True)
    server.state = state
    print(f'工作台: http://127.0.0.1:{args.port}', flush=True)

    # SIGTERM/SIGINT must go through the same shutdown path. Without this,
    # a `kill` (or systemd stop) terminates Python immediately, the listening
    # socket is left in the kernel until the process is fully reaped, and the
    # next start fails with "Address already in use".
    stop_event = threading.Event()

    def _request_shutdown(signum, _frame):
        print(f'[workbench] 收到信号 {signum}，正在关闭...', flush=True)
        stop_event.set()
        # shutdown() must not be called from the serve_forever thread.
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, _request_shutdown)
    signal.signal(signal.SIGINT, _request_shutdown)

    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        print('[workbench] 停止子服务...', flush=True)
        for name in list(state.processes):
            try:
                state.stop(name)
            except Exception as exc:
                print(f'[workbench] 停止 {name} 失败: {exc}', flush=True)
        server.server_close()
        # Give the kernel a moment to release the listening socket.
        wait_port_free(args.port, timeout=5.0,
                       host='0.0.0.0' if args.bind == '0.0.0.0' else args.bind)
        print('[workbench] 已退出', flush=True)


if __name__ == '__main__':
    main()
