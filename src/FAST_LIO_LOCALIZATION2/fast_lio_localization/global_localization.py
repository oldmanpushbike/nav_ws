#!/usr/bin/env python3

import copy
from collections import deque
from concurrent.futures import ThreadPoolExecutor
try:
    from .automatic_relocalization import search, acceptable, consistent
except ImportError:
    from automatic_relocalization import search, acceptable, consistent
import threading
import time

import open3d as o3d
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, Pose, Point, Quaternion
from nav_msgs.msg import Odometry
# from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header, String
import json
import numpy as np
import tf2_ros
from scipy.spatial.transform import Rotation
from sensor_msgs_py import point_cloud2


class FastLIOLocalization(Node):
    def __init__(self):
        super().__init__("fast_lio_localization")
        self.global_map = None
        self.T_map_to_odom = np.eye(4)
        self.cur_odom = None
        self.cur_scan = None
        self.scan_window = deque(maxlen=8)
        self.initialized = False
        self.auto_pool = ThreadPoolExecutor(max_workers=1)
        self.auto_future = None
        self.auto_candidate = None
        self.auto_confirmations = 0
        self.auto_last_attempt = 0.0
        self.auto_target = None
        self.tracking_failures = 0
        # 失效可恢复：不再把 initialized 永久置 False。
        # 跟踪失败只降级状态，持续失败超过 recover_timeout 才回到搜索/等待。
        self.tracking_degraded = False
        self.last_good_localization = 0.0
        self.consecutive_rejects = 0
        self.lost_warned = False
        self.last_fitness = 0.0
        self.last_localization_stamp = 0.0
        self.scan_received_at = 0.0
        self.odom_received_at = 0.0

        self.declare_parameters(
            namespace="",
            parameters=[
                ("automatic_initialization", False),
                ("correspondence_distance", 0.25),
                ("max_inlier_rmse", 0.2),
                ("min_correspondences", 100),
                ("max_correction_translation", 0.5),
                ("max_correction_angle_deg", 10.0),
                ("recover_timeout", 10.0),
                ("scan_stale_timeout", 1.0),
                ("sensor_timeout", 5.0),
                ("reject_tolerance", 3),
                ("map_voxel_size", 0.4),
                ("scan_voxel_size", 0.1),
                ("freq_localization", 0.5),
                ("freq_global_map", 0.25),
                ("localization_threshold", 0.8),
                ("fov", 6.28319),
                ("fov_far", 300),
                ("pcd_map_topic", "/map"),
                ("pcd_map_path", ""),
            ],
        )

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # self.pub_global_map = self.create_publisher(PointCloud2, self.get_parameter("pcd_map_topic").value, 10)
        self.pub_pc_in_map = self.create_publisher(PointCloud2, "/cur_scan_in_map", 10)
        self.pub_submap = self.create_publisher(PointCloud2, "/submap", 10)
        self.pub_map_to_odom = self.create_publisher(Odometry, "/map_to_odom", 10)
        self.pub_status = self.create_publisher(String, '/workbench/localization_status', 10)

        self.get_logger().info("Waiting for global map...")
        # global_map_msg = wait_for_message(msg_type = PointCloud2, node = self, topic = "/cloud_pcd")[1]
        # self.initialize_global_map(global_map_msg)
        
        self.initialize_global_map()
        self.get_logger().info("Global map received.")
        
        self.create_subscription(PointCloud2, "/cloud_registered", self.cb_save_cur_scan, 10)
        self.create_subscription(Odometry, "/Odometry", self.cb_save_cur_odom, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.cb_initialize_pose, 10)

        self.timer_localisation = self.create_timer(1.0 / self.get_parameter("freq_localization").value, self.localisation_timer_callback)
        # self.timer_global_map = self.create_timer(1/ self.get_parameter("freq_global_map").value, self.global_map_callback)

    def global_map_callback(self):
        # self.get_logger().info(np.array(self.global_map.points).shape)
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = "map"
        self.publish_point_cloud(self.pub_global_map, header, np.array(self.global_map.points))
        
    def pose_to_mat(self, pose):
        trans = np.eye(4)
        trans[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
        quat = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
        trans[:3, :3] = Rotation.from_quat(quat).as_matrix()
        return trans
    
    def msg_to_array(self, pc_msg):
        return point_cloud2.read_points_numpy(
            pc_msg, field_names=('x', 'y', 'z'), skip_nans=True)
    
    def registration_at_scale(self, scan, map, initial, scale, max_iteration=None):
        result_icp = o3d.pipelines.registration.registration_icp(
        self.voxel_down_sample(scan, self.get_parameter("scan_voxel_size").value * scale),
        self.voxel_down_sample(map, self.get_parameter("map_voxel_size").value * scale),
        self.get_parameter('correspondence_distance').value * scale,
        initial,
        o3d.pipelines.registration.TransformationEstimationPointToPoint(),
        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=max_iteration if max_iteration is not None else 20),
        )
        return result_icp
            
    def inverse_se3(self, trans):
        trans_inverse = np.eye(4)
        # R
        trans_inverse[:3, :3] = trans[:3, :3].T
        # t
        trans_inverse[:3, 3] = -np.matmul(trans[:3, :3].T, trans[:3, 3])
        return trans_inverse

    def publish_point_cloud(self, publisher, header, pc):
        publisher.publish(point_cloud2.create_cloud_xyz32(header, np.asarray(pc[:, :3], dtype=np.float32)))
        
    def crop_global_map_in_FOV(self, pose_estimation):
        T_odom_to_base_link = self.pose_to_mat(self.cur_odom.pose.pose)
        T_map_to_base_link = np.matmul(pose_estimation, T_odom_to_base_link)
        T_base_link_to_map = self.inverse_se3(T_map_to_base_link)

        global_map_in_map = np.array(self.global_map.points)
        global_map_in_map = np.column_stack([global_map_in_map, np.ones(len(global_map_in_map))])
        global_map_in_base_link = np.matmul(T_base_link_to_map, global_map_in_map.T).T

        if self.get_parameter("fov").value > 3.14:
            indices = np.where(
                (global_map_in_base_link[:, 0] < self.get_parameter("fov_far").value)
                & (np.abs(np.arctan2(global_map_in_base_link[:, 1], global_map_in_base_link[:, 0])) < self.get_parameter("fov").value / 2.0)
            )
        else:
            indices = np.where(
                (global_map_in_base_link[:, 0] > 0)
                & (global_map_in_base_link[:, 0] < self.get_parameter("fov_far").value)
                & (np.abs(np.arctan2(global_map_in_base_link[:, 1], global_map_in_base_link[:, 0])) < self.get_parameter("fov").value / 2.0)
            )
        global_map_in_FOV = o3d.geometry.PointCloud()
        global_map_in_FOV.points = o3d.utility.Vector3dVector(global_map_in_map[indices[0], :3])

        header = copy.deepcopy(self.cur_odom.header)
        header.frame_id = "map"
        self.publish_point_cloud(self.pub_submap, header, np.array(global_map_in_FOV.points)[::10])

        return global_map_in_FOV

    def global_localization(self, pose_estimation):
        now_mono = time.monotonic()
        scan_age = now_mono - self.scan_received_at
        odom_age = now_mono - self.odom_received_at
        scan_stale = self.get_parameter('scan_stale_timeout').value
        hard_timeout = self.get_parameter('sensor_timeout').value

        # 点云停滞：FAST-LIO 跳帧时 /cloud_registered 不再更新，此时继续用陈旧的
        # scan 做 ICP 会得到错误的 0.000 匹配，进而误判为"定位失效"。
        # 这里直接跳过本轮 ICP，保留上次有效位姿，也不累加拒绝计数。
        if scan_age > scan_stale or odom_age > scan_stale:
            self.tracking_degraded = True
            if scan_age > hard_timeout or odom_age > hard_timeout:
                reason = '雷达点云或里程计已中断（保持定位状态，等待恢复）'
            else:
                reason = f'点云/里程计停滞 {max(scan_age, odom_age):.1f}s（跳过本轮 ICP，保持上次位姿）'
            self.pub_status.publish(String(data=json.dumps(dict(
                accepted=False, fitness=0, stamp=time.time(), degraded=True, stale=True,
                reason=reason))))
            return
        scan_tobe_mapped = copy.copy(self.cur_scan)
        global_map_in_FOV = self.crop_global_map_in_FOV(pose_estimation)
        if len(scan_tobe_mapped.points) < 30 or len(global_map_in_FOV.points) < 30:
            self.tracking_degraded = True
            self.pub_status.publish(String(data=json.dumps(dict(
                accepted=False, fitness=0, stamp=time.time(), degraded=True,
                reason='有效点数不足（保持定位状态，等待恢复）'))))
            return
        
        # Coarse-to-fine ICP: the fine registration must start from the
        # coarse result, not from the original possibly rough initial pose.
        coarse = self.registration_at_scale(
            scan_tobe_mapped, global_map_in_FOV, initial=pose_estimation, scale=5, max_iteration=40)
        fine = self.registration_at_scale(
            scan_tobe_mapped, global_map_in_FOV, initial=coarse.transformation, scale=1, max_iteration=100)
        transformation, fitness = fine.transformation, fine.fitness
        delta = self.inverse_se3(pose_estimation) @ transformation
        translation_jump = float(np.linalg.norm(delta[:3, 3]))
        angle_jump = float(np.degrees(np.arccos(np.clip(
            (np.trace(delta[:3, :3]) - 1) / 2, -1, 1))))
        self.last_fitness = float(fitness)
        self.last_localization_stamp = time.time()
        threshold = self.get_parameter("localization_threshold").value
        self.get_logger().info(
            f"ICP coarse={coarse.fitness:.3f} fine={fitness:.3f} rmse={fine.inlier_rmse:.3f}")
        self.pub_status.publish(String(data=json.dumps(dict(
            accepted=bool(fitness > threshold), fitness=float(fitness),
            threshold=float(threshold), stamp=time.time(),
            transform=transformation.tolist() if fitness > threshold else None))))
        now = time.monotonic()
        if fitness > threshold:
            self.T_map_to_odom = transformation
            self.publish_odom(transformation)
            self.consecutive_rejects = 0
            self.last_good_localization = now
            self.lost_warned = False
            if self.tracking_degraded:
                self.tracking_degraded = False
                self.get_logger().info("Localization recovered.")
        else:
            self.consecutive_rejects += 1
            was_degraded = self.tracking_degraded
            self.tracking_degraded = True
            self.get_logger().warn(
                f"Localization rejected: fitness={fitness:.3f} < threshold={threshold:.3f} "
                f"(rejects={self.consecutive_rejects})")
            # 只有持续失败超过 recover_timeout 才真正放弃。日志只在首次进入
            # "已失效"状态时打印，避免每秒刷屏。
            recover_timeout = self.get_parameter('recover_timeout').value
            lost = now - self.last_good_localization > recover_timeout
            if lost and not self.lost_warned:
                self.lost_warned = True
                if self.get_parameter('automatic_initialization').value:
                    self.initialized = False
                    self.auto_candidate = None
                    self.auto_confirmations = 0
                    self.get_logger().warn(
                        f"Localization lost for {recover_timeout:.0f}s; restarting global search.")
                else:
                    self.get_logger().warn(
                        f"Localization lost for {recover_timeout:.0f}s; waiting for recovery.")
            elif not lost and was_degraded:
                self.get_logger().info(
                    f"Localization degraded (rejects={self.consecutive_rejects}); "
                    f"still within {recover_timeout:.0f}s recovery window.")


    def voxel_down_sample(self, pcd, voxel_size):
        # print(pcd)
        
        try:
            pcd_down = pcd.voxel_down_sample(voxel_size)
        
        except Exception as e:
            # for opend3d 0.7 or lower
            pcd_down = o3d.geometry.voxel_down_sample(pcd, voxel_size)
            
        return pcd_down

    def cb_save_cur_odom(self, msg):
        self.cur_odom = msg
        self.odom_received_at = time.monotonic()
        
    def cb_save_cur_scan(self, msg):
        pc = self.msg_to_array(msg)
        pc = pc[np.isfinite(pc).all(axis=1)]
        self.scan_received_at = time.monotonic()
        self.cur_scan = o3d.geometry.PointCloud()
        self.cur_scan.points = o3d.utility.Vector3dVector(pc)
        self.scan_window.append(pc)
        self.publish_point_cloud(self.pub_pc_in_map, msg.header, pc)
        
    def initialize_global_map(self): #, pc_msg):
        # self.global_map = o3d.geometry.PointCloud()
        # self.global_map.points = o3d.utility.Vector3dVector(self.msg_to_array(pc_msg)[:, :3])
        self.global_map = o3d.io.read_point_cloud(self.get_parameter("pcd_map_path").value)
        self.auto_dense_map = self.global_map.voxel_down_sample(0.15)
        self.global_map = self.voxel_down_sample(self.global_map, self.get_parameter("map_voxel_size").value)
        if len(self.global_map.points) < 30:
            raise ValueError('定位地图为空或有效点数不足')
        # o3d.io.write_point_cloud("/home/wheelchair2/laksh_ws/pcds/lab_map_with_outside_corridor (with ground pcd)_downsampled.pcd", self.global_map)
        self.get_logger().info("Global map received.")

    def cb_initialize_pose(self, msg):
        """上游逻辑恢复：initial pose 直接作为 map->odom 初值。"""
        initial_pose = self.pose_to_mat(msg.pose.pose)
        self.initialized = True
        self.tracking_degraded = False
        self.consecutive_rejects = 0
        self.last_good_localization = time.monotonic()
        self.get_logger().info(
            "Initial pose received; waiting for ICP acceptance before treating localization as valid.")

        self.T_map_to_odom = initial_pose
        if self.cur_scan is not None and self.cur_odom is not None:
            self.global_localization(initial_pose)
            
    def publish_odom(self, transform):
        odom_msg = Odometry()
        xyz = transform[:3, 3]
        quat = Rotation.from_matrix(transform[:3, :3]).as_quat()
        odom_msg.pose.pose = Pose(
            position = Point(x = xyz[0], y = xyz[1], z = xyz[2]), 
            orientation = Quaternion(x = quat[0], y = quat[1], z = quat[2], w = quat[3])
        )
        odom_msg.header.stamp = self.get_clock().now().to_msg()
        odom_msg.header.frame_id = "map"
        self.pub_map_to_odom.publish(odom_msg)

    def automatic_initialization_tick(self):
        def status(reason, **extra):
            self.pub_status.publish(String(data=json.dumps(dict(
                accepted=False, fitness=0, stamp=time.time(), reason=reason, **extra))))
        fresh = (time.monotonic() - self.scan_received_at < 2 and
                 time.monotonic() - self.odom_received_at < 2)
        if not fresh or self.cur_scan is None:
            status('等待新鲜雷达扫描和里程计，运动授权应保持禁用')
            self.auto_candidate = None
            self.auto_confirmations = 0
            return
        if self.auto_future is not None:
            if not self.auto_future.done():
                status('全图特征搜索中，尚未定位')
                return
            future, self.auto_future = self.auto_future, None
            try:
                candidate, scan_time = future.result()
                if time.monotonic() - scan_time > 20 or not acceptable(candidate):
                    self.auto_candidate = None
                    self.auto_confirmations = 0
                    status('自动定位候选被拒绝', candidate_fitness=candidate['fitness'], rmse=candidate['rmse'])
                    return
                t = candidate['transform']
                self.auto_confirmations = (self.auto_confirmations + 1
                    if self.auto_candidate is not None and consistent(self.auto_candidate, t) else 1)
                self.auto_candidate = t
                status('自动定位候选验证中（实验功能）', confirmations=self.auto_confirmations,
                       candidate_fitness=candidate['fitness'], rmse=candidate['rmse'])
                if self.auto_confirmations >= 1:
                    self.T_map_to_odom = t
                    self.initialized = True
                    self.tracking_degraded = False
                    self.consecutive_rejects = 0
                    self.last_good_localization = time.monotonic()
                    # Run normal tracking on a current scan before publishing a transform.
                    self.global_localization(t)
            except Exception as exc:
                self.auto_candidate = None
                self.auto_confirmations = 0
                status('自动定位搜索失败：' + str(exc))
            return
        if time.monotonic() - self.auto_last_attempt < 5:
            return
        self.auto_last_attempt = time.monotonic()
        scan = o3d.geometry.PointCloud()
        scan.points = o3d.utility.Vector3dVector(np.vstack(list(self.scan_window)))
        scan_time = self.scan_received_at
        def run():
            if self.auto_target is None:
                self.auto_target = self.global_map
            return search(scan, self.auto_target, dense_target=self.auto_dense_map), scan_time
        self.auto_future = self.auto_pool.submit(run)
        status('开始全图特征搜索，不发布运动命令')

    def localisation_timer_callback(self):
        if not self.initialized and self.get_parameter('automatic_initialization').value:
            self.automatic_initialization_tick()
            return
        if not self.initialized:
            self.get_logger().info("Waiting for initial pose...")
            return
        
        if self.cur_scan is not None and self.cur_odom is not None:
            self.global_localization(self.T_map_to_odom)


def main(args=None):
    rclpy.init(args=args)
    node = FastLIOLocalization()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()