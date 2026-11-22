"""Open3D 定位节点启动（替代 FAST_LIO_LOCALIZATION2 的 Python 版本）。

用法：
  ros2 launch open3d_loc open3d_loc.launch.py \
      map_path:=/path/to/bundle/localization.pcd \
      initialpose:="[x, y, z, roll, pitch, yaw]"

不启动 FAST-LIO 和雷达驱动，需另外启动（或由工作台统一拉起）。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('open3d_loc')
    default_yaml = os.path.join(share, 'config', 'open3d_loc.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('map_path', description='离线点云地图路径（.pcd/.ply）'),
        DeclareLaunchArgument('odometry_topic', default_value='/Odometry'),
        DeclareLaunchArgument('scan_topic', default_value='/cloud_registered'),
        DeclareLaunchArgument('loc_period', default_value='1.0'),
        DeclareLaunchArgument('voxel_size', default_value='0.3'),
        DeclareLaunchArgument('threshold_fitness_init', default_value='0.6'),
        DeclareLaunchArgument('threshold_fitness', default_value='0.8'),
        # 初始位姿分量（map->camera_init）。机器人不在原点时请填写实际值。
        DeclareLaunchArgument('init_x', default_value='0.0'),
        DeclareLaunchArgument('init_y', default_value='0.0'),
        DeclareLaunchArgument('init_z', default_value='0.0'),
        DeclareLaunchArgument('init_roll', default_value='0.0'),
        DeclareLaunchArgument('init_pitch', default_value='0.0'),
        DeclareLaunchArgument('init_yaw', default_value='0.0'),

        Node(
            package='open3d_loc',
            executable='open3d_loc_node',
            name='open3d_loc',
            output='screen',
            parameters=[
                default_yaml,
                {
                    'map_path': LaunchConfiguration('map_path'),
                    'odometry_topic': LaunchConfiguration('odometry_topic'),
                    'scan_topic': LaunchConfiguration('scan_topic'),
                    'loc_period': ParameterValue(
                        LaunchConfiguration('loc_period'), value_type=float),
                    'voxel_size': ParameterValue(
                        LaunchConfiguration('voxel_size'), value_type=float),
                    'threshold_fitness_init': ParameterValue(
                        LaunchConfiguration('threshold_fitness_init'), value_type=float),
                    'threshold_fitness': ParameterValue(
                        LaunchConfiguration('threshold_fitness'), value_type=float),
                    'init_x': ParameterValue(LaunchConfiguration('init_x'), value_type=float),
                    'init_y': ParameterValue(LaunchConfiguration('init_y'), value_type=float),
                    'init_z': ParameterValue(LaunchConfiguration('init_z'), value_type=float),
                    'init_roll': ParameterValue(
                        LaunchConfiguration('init_roll'), value_type=float),
                    'init_pitch': ParameterValue(
                        LaunchConfiguration('init_pitch'), value_type=float),
                    'init_yaw': ParameterValue(
                        LaunchConfiguration('init_yaw'), value_type=float),
                },
            ],
        ),
    ])
