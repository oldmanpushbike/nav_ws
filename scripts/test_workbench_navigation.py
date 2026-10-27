#!/usr/bin/env python3
"""Offline ROS integration: original planner/controller and localization TF. No SDK bridge."""
import os
os.environ['ROS_DOMAIN_ID']='73'
import signal
import subprocess
import time
from pathlib import Path
import numpy as np
import rclpy
from nav_msgs.msg import Odometry, Path as RosPath
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener, TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from rclpy.qos import QoSProfile, DurabilityPolicy

ws=Path(__file__).resolve().parents[1]
package=ws/'maps/bundle_20261012_181058_934007/navigation'
processes=[]
rclpy.init()
node=rclpy.create_node('test_workbench_navigation')
buffer=Buffer(); listener=TransformListener(buffer,node)
broadcaster=TransformBroadcaster(node)
odom_pub=node.create_publisher(Odometry,'/Odometry',10)
map_pub=node.create_publisher(Odometry,'/map_to_odom',10)
qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
start_pub=node.create_publisher(PointStamped,'/start_point',qos)
goal_pub=node.create_publisher(PointStamped,'/goal_point',qos)
pose_pub=node.create_publisher(PoseStamped,'/goal_pose',qos)
paths=[]
velocities=[]
execute_pub=node.create_publisher(Bool,'/start_navigation',10)
node.create_subscription(Twist,'/cmd_vel',lambda msg:velocities.append(msg),10)
executed=False
node.create_subscription(RosPath,'/planned_path',lambda msg:paths.append(msg),10)
try:
    log=(Path('/tmp/workbench_nav_integration.log')).open('w')
    for command in (
        ['ros2','launch',str(ws/'scripts/workbench_navigation.launch.py'),f'package_path:={package}'],
        ['python3',str(ws/'src/FAST_LIO_LOCALIZATION2/fast_lio_localization/transform_fusion.py')]):
        processes.append(subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
    with np.load(package/'layers.npz') as data:
        points=data['traversable_points']
    start_xyz=points[0]
    distance=np.linalg.norm(points-start_xyz,axis=1)
    choices=np.where((distance>.3)&(distance<.7))[0]
    goal_xyz=points[choices[0]]
    deadline=time.monotonic()+60
    sent=0
    while time.monotonic()<deadline:
        for pub,frame,xyz in ((odom_pub,'camera_init',start_xyz),(map_pub,'map',[0,0,0])):
            msg=Odometry();msg.header.frame_id=frame;msg.child_frame_id='body'
            msg.header.stamp=node.get_clock().now().to_msg()
            msg.pose.pose.orientation.w=1.
            msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z=map(float,xyz)
            pub.publish(msg)
        tf=TransformStamped();tf.header.frame_id='camera_init';tf.child_frame_id='body'
        tf.header.stamp=node.get_clock().now().to_msg();tf.transform.rotation.w=1.
        tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z=map(float,start_xyz)
        broadcaster.sendTransform(tf)
        rclpy.spin_once(node,timeout_sec=.1)
        if buffer.can_transform('map','base_link',rclpy.time.Time()) and time.monotonic()-sent>5:
            for pub,xyz in ((start_pub,start_xyz),(goal_pub,goal_xyz)):
                msg=PointStamped();msg.header.frame_id='map';msg.header.stamp=node.get_clock().now().to_msg()
                msg.point.x,msg.point.y,msg.point.z=map(float,xyz);pub.publish(msg)
            goal=PoseStamped();goal.header=msg.header;goal.pose.orientation.w=1.
            goal.pose.position.x,goal.pose.position.y,goal.pose.position.z=map(float,goal_xyz)
            pose_pub.publish(goal);sent=time.monotonic()
        if any(msg.poses for msg in paths) and not executed:
            execute_pub.publish(Bool(data=True))
            executed=True
        if executed and any(abs(v.linear.x)+abs(v.linear.y)+abs(v.angular.z)>.001 for v in velocities):
            print('PASS: paired map autoload, localization TF, goal planning, controller velocity output (no hardware bridge)')
            break
    else:
        raise RuntimeError('offline integration failed; see /tmp/workbench_nav_integration.log')
finally:
    for process in reversed(processes):
        os.killpg(process.pid,signal.SIGINT)
        process.wait(timeout=30)
    node.destroy_node();rclpy.shutdown()
