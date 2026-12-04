"""隔离 ROS 域的合成重定位测试；不使用雷达、机器人或实际地图。

source /opt/ros/jazzy/setup.bash
ROS_DOMAIN_ID=92 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OMP_NUM_THREADS=2 \
  python3 tests/test_open3d_relocalization.py /tmp/go2w-open3d-loc-review-build/open3d_loc_node
"""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import String


def rotation(pitch, yaw):
    cp, sp, cy, sy = math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array([[cy*cp, -sy, cy*sp], [sy*cp, cy, sy*sp], [-sp, 0, cp]])


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '92':
        raise RuntimeError('This test requires isolated ROS_DOMAIN_ID=92')
    os.environ['OMP_NUM_THREADS'] = '2'
    rclpy.init()
    node = rclpy.create_node('synthetic_relocalization_test')
    odom_pub = node.create_publisher(Odometry, '/Odometry', 10)
    scan_pub = node.create_publisher(PointCloud2, '/cloud_registered', 10)
    imu_pub = node.create_publisher(Imu, '/livox/imu', 10)
    initial_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    statuses = []
    node.create_subscription(String, '/workbench/localization_status',
                             lambda msg: statuses.append(json.loads(msg.data)), 100)
    points = np.array([(i*.13, j*.13, 0) for i in range(-15, 16) for j in range(-15, 16)] +
                      [(i*.13, 2.7, j*.13+2) for i in range(-15, 16) for j in range(-15, 16)] +
                      [(2.3, i*.13, j*.13+2) for i in range(-15, 16) for j in range(-15, 16)])
    body_rotation = rotation(math.radians(13), math.pi/2)
    odom_rotation = rotation(0, .2)
    body_position = np.array([3., -1., .4])
    odom_position = np.array([.5, -.3, .1])
    transform = np.eye(4)
    transform[:3, :3] = body_rotation @ odom_rotation.T
    transform[:3, 3] = body_position - transform[:3, :3] @ odom_position
    scan_points = np.asarray((points - transform[:3, 3]) @ transform[:3, :3], dtype='<f4')
    acceleration = body_rotation.T @ np.array([0., 0., 1.])
    odom = Odometry()
    odom.header.frame_id, odom.child_frame_id = 'camera_init', 'body'
    odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = odom_position.tolist()
    odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(.1), math.cos(.1)
    scan = PointCloud2()
    scan.header.frame_id = 'camera_init'
    scan.height, scan.width, scan.point_step = 1, len(scan_points), 12
    scan.row_step, scan.is_dense = len(scan_points)*12, True
    scan.fields = [PointField(name=name, offset=index*4, datatype=PointField.FLOAT32, count=1)
                   for index, name in enumerate(('x', 'y', 'z'))]
    scan.data = scan_points.tobytes()
    imu = Imu()
    imu.header.frame_id = 'livox_frame'
    imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = acceleration.tolist()

    def pump(duration, publish=True, predicate=None):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            if publish:
                stamp = node.get_clock().now().to_msg()
                odom.header.stamp = scan.header.stamp = imu.header.stamp = stamp
                odom_pub.publish(odom)
                scan_pub.publish(scan)
                imu_pub.publish(imu)
            rclpy.spin_once(node, timeout_sec=.01)
            time.sleep(.005)
            if predicate and predicate():
                return True
        return bool(predicate and predicate())

    try:
        with tempfile.TemporaryDirectory() as directory:
            pcd = Path(directory) / 'synthetic.pcd'
            with pcd.open('w') as output:
                output.write('VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n')
                output.write(f'WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA ascii\n')
                np.savetxt(output, points)
            log = Path(directory) / 'node.log'
            with log.open('w') as stream:
                proc = subprocess.Popen([sys.argv[1], '--ros-args', '-p', f'map_path:={pcd}',
                                         '-p', 'voxel_size:=0.1', '-p', 'loc_period:=0.15',
                                         '-p', 'init_x:=3.0', '-p', 'init_y:=-1.0',
                                         '-p', 'init_z:=0.4', '-p', f'init_yaw:={math.pi/2}'],
                                        stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
                try:
                    assert pump(20, predicate=lambda: any(s.get('accepted') for s in statuses)), 'did not converge'
                    accepted = next(s for s in reversed(statuses) if s.get('accepted'))
                    assert accepted['algorithm'] == 'gravity_initialized_icp_v2'
                    assert accepted['pipeline_revision'] == 'cached_map_release_v3'
                    assert accepted['compute_ms'] < 3000
                    assert accepted['preview_transform']
                    assert accepted['gravity_ready']
                    assert np.linalg.norm(np.array(accepted['transform']) - transform) < .04
                    assert any('候选验证中' in s.get('reason', '') for s in statuses)
                    statuses.clear()
                    pose = PoseWithCovarianceStamped()
                    pose.header.frame_id = 'map'
                    pose.pose.pose.position.x, pose.pose.pose.position.y, pose.pose.pose.position.z = body_position.tolist()
                    pose.pose.pose.orientation.z, pose.pose.pose.orientation.w = math.sin(math.pi/4), math.cos(math.pi/4)
                    initial_pub.publish(pose)
                    assert pump(10, predicate=lambda: any('已接收新初值' in s.get('reason', '') for s in statuses))
                    assert pump(10, predicate=lambda: any(s.get('accepted') for s in statuses))
                    pump(.2)
                    statuses.clear()
                    assert pump(5, publish=False, predicate=lambda: any('停滞' in s.get('reason', '') for s in statuses))
                    assert not statuses[-1]['accepted']
                except Exception:
                    print(log.read_text()[-8000:], file=sys.stderr)
                    raise
                finally:
                    if proc.poll() is None:
                        os.killpg(proc.pid, signal.SIGINT)
                        try:
                            proc.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            os.killpg(proc.pid, signal.SIGKILL)
                            proc.wait()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print('isolated ROS test: 13-degree tilt, 90-degree heading, nonzero odometry, reinitialize and stale inputs: passed')


if __name__ == '__main__':
    main()
