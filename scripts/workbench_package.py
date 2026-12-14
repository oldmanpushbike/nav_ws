#!/usr/bin/env python3
"""Offline pipeline using the project's converter, planner and package manager.
Runs in an isolated ROS domain; never starts controller or robot SDK bridge.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from datetime import datetime
import shutil
import hashlib


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('source', type=Path)
    parser.add_argument('--resolution', type=float, default=0.2)
    parser.add_argument('--radius', type=float, default=0.25)
    parser.add_argument('--nav-height', type=float, default=1.5,
                        help='导航层保留高度（相对地面，米）；天花板/桌面不进导航图，定位图不受影响')
    parser.add_argument('--domain', type=int, default=71)
    parser.add_argument('--output-dir', type=Path)
    args = parser.parse_args()
    live_domain = int(os.environ.get('ROS_DOMAIN_ID', '30'))
    if args.domain == live_domain:
        raise ValueError('离线地图处理不能使用实时机器人 domain')
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    if not .1 <= args.resolution <= .5 or not .2 <= args.radius <= 1.5:
        raise ValueError('分辨率或机器人半径超出范围')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from visualization_msgs.msg import Marker
    from jie_map_msgs.srv import SaveNavigationMapPackage, GetNavigationMapMeta
    import numpy as np
    ws = Path(__file__).resolve().parents[1]
    build_id = datetime.now().strftime('bundle_%Y%m%d_%H%M%S_%f')
    out = args.output_dir or ws / 'maps' / build_id
    out.mkdir(parents=True, exist_ok=args.output_dir is not None)
    processes = []
    rclpy.init()
    node = Node('workbench_package_builder')
    occupied = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(Marker, '/octomap_occupied_markers', lambda msg: occupied.__setitem__(slice(None), [msg]), qos)

    def spawn(name, params):
        log = (out / (name.replace('/', '_') + '.log')).open('w')
        command = ['ros2', 'run', *name.split('/'), '--ros-args']
        for key, value in params.items():
            command += ['-p', f'{key}:={value}']
        try:
            p = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            processes.append(p)
        finally:
            log.close()

    def wait_future(future, seconds):
        deadline = time.monotonic() + seconds
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
            if any(p.poll() is not None for p in processes):
                raise RuntimeError('地图处理节点退出，请检查 bundle 目录中的日志')
        if not future.done():
            raise TimeoutError('地图处理超时')
        return future.result()

    try:
        print(f'输出目录：{out}', flush=True)
        shutil.copy2(args.source, out/'localization.pcd')
        if args.source.with_name('processing.json').exists():
            shutil.copy2(args.source.with_name('processing.json'), out/'source_processing.json')
        spawn('octo_planner/jie_path_node', dict(robot_radius=args.radius, require_ground_support='true',
              strict_direct_ground_support='false', ground_support_depth_cells=1,
              ground_support_xy_radius_cells=1, preblocked_costmap_weight=2.5, map_id=build_id,
              navigation_max_height=1.5, step_free_cells=1, step_cost_cells=2,
              step_blocked_cells=3, min_region_cells=4,
              step_penalty_weight=2.0, step_penalty_radius=1,
              wall_cost_max=8.0, wall_cost_falloff=1.8,
              turn_penalty_weight=6.0))
        spawn('jie_octomap/map_package_manager', {})
        spawn('jie_octomap/octomap_to_occupied_markers_node', {})
        # Navigation occupancy layer is cropped to a floor-relative height band so
        # ceilings / table tops cannot become traversable candidates. The
        # localization PCD is copied untouched above.
        spawn('jie_octomap/pcd_to_octomap_node', dict(pcd_file=out/'localization.pcd', resolution=args.resolution,
              min_points_per_voxel=1, min_cluster_voxels=1, output_bt=out/'map.bt',
              auto_crop_by_height='true', floor_z=0.0, navigation_max_height=args.nav_height))
        meta_client = node.create_client(GetNavigationMapMeta, '/jie_path_node/get_meta')
        save_client = node.create_client(SaveNavigationMapPackage, '/map_package_manager/save_package')
        deadline = time.monotonic()+600
        ready = False
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
            if any(p.poll() is not None for p in processes):
                raise RuntimeError('地图处理节点退出，请检查日志')
            if meta_client.service_is_ready() and save_client.service_is_ready() and occupied:
                meta = wait_future(meta_client.call_async(GetNavigationMapMeta.Request()), 600)
                if meta.success:
                    ready = True
                    break
        if not ready:
            raise TimeoutError('等待 OctoMap 或规划层就绪超时')
        request = SaveNavigationMapPackage.Request()
        request.package_path = str(out/'navigation')
        request.overwrite = False
        # Save service re-computes and exports all planner layers.
        result = None
        for _ in range(5):
            result = wait_future(save_client.call_async(request), 180)
            if result.success:
                break
            print(f'等待规划层：{result.message}', flush=True)
            time.sleep(1)
        if result is None or not result.success:
            raise RuntimeError(result.message if result else '地图包保存失败')
        marker = occupied[-1]
        np.savez_compressed(out/'occupied_preview.npz',
            points=np.array([[p.x,p.y,p.z] for p in marker.points], dtype=np.float32))
        with (out/'localization.pcd').open('rb') as f:
            pcd_sha256 = hashlib.file_digest(f, 'sha256').hexdigest()
        manifest = dict(localization_pcd='localization.pcd', navigation_package='navigation',
            source=str(args.source.resolve()), resolution=args.resolution, robot_radius=args.radius,
            status='generated_requires_review', octomap_binary='map.bt',
            localization_sha256=pcd_sha256,
            warning='占据点构建，未知空间不等于已验证空闲；机器人模型是半径近似，未实机验证')
        (out/'bundle.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
        print(f'地图包完成：{out}\n需检查占据层、可通行层和禁行层；未启动导航或机器人运动。', flush=True)
    finally:
        for p in reversed(processes):
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
                try:
                    p.wait(timeout=60)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGTERM)
                    p.wait(timeout=10)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
