"""Unified controller + trajectory adapter.

Replaces both `d1_controller` and SCAN's `closed_loop_controller`:

    /planned_path  or  /planning/bspline
                ↓  trajectory_adapter
        /local_trajectory  (TimedTrajectory)
                ↓  trajectory_controller
             /cmd_vel

Arguments:
  source       : path | bspline      (which planner feeds the controller)
  cruise_speed : m/s, used to time-parameterise polylines
  max_vx/max_vy/max_vyaw : speed limits for this run
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('go2w_nav_controller')
    controller_yaml = os.path.join(share, 'config', 'controller.yaml')
    adapter_yaml = os.path.join(share, 'config', 'adapter.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('source', default_value='path'),
        DeclareLaunchArgument('cruise_speed', default_value='0.35'),
        DeclareLaunchArgument('max_vx', default_value='0.35'),
        DeclareLaunchArgument('max_vy', default_value='0.10'),
        DeclareLaunchArgument('max_vyaw', default_value='0.6'),

        Node(
            package='go2w_nav_controller',
            executable='trajectory_adapter_node',
            name='trajectory_adapter',
            output='screen',
            parameters=[
                adapter_yaml,
                {
                    'source': LaunchConfiguration('source'),
                    'cruise_speed': ParameterValue(
                        LaunchConfiguration('cruise_speed'), value_type=float),
                },
            ],
        ),
        Node(
            package='go2w_nav_controller',
            executable='trajectory_controller_node',
            name='trajectory_controller',
            output='screen',
            parameters=[
                controller_yaml,
                {
                    'max_vx': ParameterValue(LaunchConfiguration('max_vx'), value_type=float),
                    'max_vy': ParameterValue(LaunchConfiguration('max_vy'), value_type=float),
                    'max_vyaw': ParameterValue(
                        LaunchConfiguration('max_vyaw'), value_type=float),
                },
            ],
        ),
    ])
