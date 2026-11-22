"""Open3D 定位节点端到端测试。

模拟 FAST-LIO：
  · /Odometry          机器人在 odom 系下的位姿（这里固定不动）
  · /cloud_registered  从地图里裁一块"扫描"当作实时点云

若地图与扫描取自同一地图，定位应当收敛到接近单位变换。

用法：python3 scripts/test_open3d_loc_e2e.py <map.pcd>
"""

import sys
import time

import numpy as np
import open3d as o3d
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField


def make_cloud_msg(points, frame_id, stamp):
    arr = np.asarray(points, dtype=np.float32)
    msg = PointCloud2()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    msg.height = 1
    msg.width = len(arr)
    msg.fields = [
        PointField(name='x', offset=0, datatype=7, count=1),
        PointField(name='y', offset=4, datatype=7, count=1),
        PointField(name='z', offset=8, datatype=7, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * len(arr)
    msg.is_dense = True
    msg.data = arr.tobytes()
    return msg


def main(map_path: str) -> int:
    rclpy.init()
    node = Node('open3d_loc_e2e')

    cloud = o3d.io.read_point_cloud(map_path)
    all_pts = np.asarray(cloud.points)
    if len(all_pts) == 0:
        print(f'❌ 地图为空: {map_path}')
        return 1
    print(f'地图: {len(all_pts):,} 点')

    # 机器人放在地图某处，取周围 6 m 作为"实时扫描"。
    center = np.array([3.0, 0.0, 0.5])
    d = np.linalg.norm(all_pts - center, axis=1)
    scan_pts = all_pts[d < 6.0]
    if len(scan_pts) < 200:
        center = all_pts.mean(axis=0)
        scan_pts = all_pts
        print('地图较小，改用整体点云')
    print(f'模拟扫描: {len(scan_pts):,} 点，中心 {center.round(2)}')

    got = {}

    def on_status(msg):
        got['status'] = msg.data

    from std_msgs.msg import String
    node.create_subscription(String, '/workbench/localization_status', on_status, 10)

    odom_pub = node.create_publisher(Odometry, '/Odometry', 10)
    scan_pub = node.create_publisher(PointCloud2, '/cloud_registered', 5)


    t0 = time.time()
    while time.time() - t0 < 30:
        stamp = node.get_clock().now().to_msg()
        # 机器人位姿固定在 odom 原点（模拟 FAST-LIO 刚启动）
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'camera_init'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.orientation.w = 1.0
        odom_pub.publish(odom)
        scan_pub.publish(make_cloud_msg(scan_pts, 'camera_init', stamp))
        rclpy.spin_once(node, timeout_sec=0.05)
        if 'status' in got and '"accepted":true' in got['status'].replace(' ', ''):
            break

    status = got.get('status', '(无状态)')
    print(f'状态: {status[:200]}')
    ok = '"accepted":true' in status.replace(' ', '')
    print('结果:', '✅ 定位收敛' if ok else '❌ 未收敛')
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else ''))
