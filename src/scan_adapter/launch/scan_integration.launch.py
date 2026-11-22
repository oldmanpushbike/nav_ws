"""SCAN-Planner integration launch for Go2-W.

Wires the existing stack to SCAN-Planner:

  TF (map -> body)          --> /body_pose      (tf_to_odometry)
  TF (map -> livox_frame)   --> /sensor_pose    (tf_to_odometry)
  /cloud_registered_body    --> cloud           (already body frame)
  /planned_path             --> initial_path    (global A* output)
  planning/bspline          --> closed_loop_controller --> /cmd_vel

The legacy d1_controller must NOT run at the same time, otherwise both nodes
publish to /cmd_vel. Use `controller_mode:=scan` (default) and stop the
workbench navigation stack's controller first.

Arguments:
  map_frame      : map
  body_frame     : body
  sensor_frame   : livox_frame
  cloud_topic    : /cloud_registered_body
  reference_path : /planned_path
  cmd_vel_topic  : /cmd_vel
  navi_mode      : 3 (reference path) - fixed by this launch
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    adapter_share = get_package_share_directory("scan_adapter")
    scan_share = get_package_share_directory("scan_planner")

    planner_yaml = os.path.join(adapter_share, "config", "scan_planner_go2w.yaml")
    controller_yaml = os.path.join(adapter_share, "config", "scan_controller_go2w.yaml")

    map_frame = LaunchConfiguration("map_frame").perform(context)
    body_frame = LaunchConfiguration("body_frame").perform(context)
    sensor_frame = LaunchConfiguration("sensor_frame").perform(context)
    cloud_topic = LaunchConfiguration("cloud_topic").perform(context)
    reference_path = LaunchConfiguration("reference_path").perform(context)
    cmd_vel_topic = LaunchConfiguration("cmd_vel_topic").perform(context)

    actions = [
        # 1) TF -> Odometry bridge (SCAN consumes Odometry, not TF)
        Node(
            package="scan_adapter",
            executable="tf_to_odometry_node",
            name="tf_to_odometry",
            output="screen",
            parameters=[{
                "map_frame": map_frame,
                "body_frame": body_frame,
                "sensor_frame": sensor_frame,
                "body_pose_topic": "/body_pose",
                "sensor_pose_topic": "/sensor_pose",
                "publish_rate": 50.0,
            }],
        ),
        # 2) Path relay: /planned_path -> /initial_path (latched, so a late
        #    starting planner still receives the current global plan)
        Node(
            package="scan_adapter",
            executable="path_relay_node",
            name="path_relay",
            output="screen",
            parameters=[{
                "input_path": reference_path,
                "output_path": "/initial_path",
                # Burst only: continuous republishing makes SCAN replan every
                # second, resetting the controller's execution timer.
                "repeat_count": 5,
                "repeat_period_ms": 400,
            }],
        ),
        # 3) SCAN planner: reference-path tracking + local obstacle avoidance
        Node(
            package="scan_planner",
            executable="scan_planner_node",
            name="scan_planner_node",
            output="screen",
            parameters=[planner_yaml, {
                "grid_map.frame_id": map_frame,
                "fsm.navi_mode": 3,
            }],
            remappings=[
                ("body_pose", "/body_pose"),
                ("sensor_pose", "/sensor_pose"),
                ("cloud", cloud_topic),
                ("initial_path", "/initial_path"),
            ],
        ),
        # 4) SCAN closed-loop controller (B-spline time-ahead tracking)
        Node(
            package="scan_planner",
            executable="closed_loop_controller",
            name="closed_loop_controller",
            output="screen",
            parameters=[controller_yaml],
            remappings=[
                ("body_pose", "/body_pose"),
                ("planning/bspline", "/planning/bspline"),
                ("cmd_vel", cmd_vel_topic),
            ],
        ),
    ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument("body_frame", default_value="body"),
        DeclareLaunchArgument("sensor_frame", default_value="livox_frame"),
        DeclareLaunchArgument("cloud_topic", default_value="/cloud_registered_body"),
        DeclareLaunchArgument("reference_path", default_value="/planned_path"),
        DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel"),
        OpaqueFunction(function=_setup),
    ])
