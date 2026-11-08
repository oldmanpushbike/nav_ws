"""Original jie planner/controller with a workbench-selected paired package."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
import sys
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
import yaml


def generate_launch_description():
    config = yaml.safe_load((Path(get_package_share_directory('octo_planner'))/'config/nav_params.yaml').read_text())
    package_path = LaunchConfiguration('package_path')
    controller = config.get('d1_controller', {}).get('ros__parameters', {})
    controller.update(dict(map_frame='map', base_frame='base_link', require_start_command=True,
                           require_localization_valid=True,
                           enable_tracking_debug_view=False, robot_center_offset_x=0.0))
    return LaunchDescription([
        DeclareLaunchArgument('package_path'),
        DeclareLaunchArgument('radius', default_value='0.55'),
        DeclareLaunchArgument('launch_web', default_value='false'),
        DeclareLaunchArgument('web_port', default_value='8081'),
        DeclareLaunchArgument('web_bind', default_value='127.0.0.1'),
        DeclareLaunchArgument('rosbridge_bind', default_value='127.0.0.1'),
        # Diagnostic: disable heuristic preblocking to check whether narrow
        # corridors are rejected by the automatic mask rather than by the map.
        ExecuteProcess(cmd=[sys.executable,
            str(Path(get_package_share_directory('jie_octomap')).parents[1]/'lib/jie_octomap/no_cache_http_server.py'),
            '--bind', LaunchConfiguration('web_bind'), '--port', LaunchConfiguration('web_port'),
            '--directory', str(Path(get_package_share_directory('jie_octomap'))/'web')],
            condition=IfCondition(LaunchConfiguration('launch_web')), output='screen'),
        Node(package='rosapi', executable='rosapi_node',
             condition=IfCondition(LaunchConfiguration('launch_web')), output='screen'),
        Node(package='rosbridge_server', executable='rosbridge_websocket',
             parameters=[dict(address=LaunchConfiguration('rosbridge_bind'), port=9090)],
             condition=IfCondition(LaunchConfiguration('launch_web')), output='screen'),
        Node(package='jie_octomap', executable='octomap_to_occupied_markers_node',
             output='screen'),
        Node(package='jie_octomap', executable='web_click_selector.py', parameters=[dict(
            robot_radius=ParameterValue(LaunchConfiguration('radius'), value_type=float),
            require_ground_support=True, strict_direct_ground_support=False,
            ground_support_xy_radius_cells=1, ground_support_depth_cells=1)],
            condition=IfCondition(LaunchConfiguration('launch_web')), output='screen'),
        Node(package='tf2_ros', executable='static_transform_publisher', name='workbench_body_base',
             arguments=['--frame-id', 'body', '--child-frame-id', 'base_link']),
        Node(package='octo_planner', executable='jie_path_node', parameters=[dict(
            robot_radius=ParameterValue(LaunchConfiguration('radius'), value_type=float),
            require_ground_support=True, strict_direct_ground_support=False,
            ground_support_xy_radius_cells=1, ground_support_depth_cells=1,
            preblocked_costmap_radius_cells=3, preblocked_costmap_weight=2.5,
            navigation_max_height=1.5, step_free_cells=1, step_cost_cells=2,
            step_blocked_cells=3, min_region_cells=4,
            step_penalty_weight=2.0, step_penalty_radius=1,
            wall_cost_max=8.0, wall_cost_falloff=1.8, turn_penalty_weight=6.0,
            max_iterations=500000, snap_search_radius_cells=4)], output='screen'),
        Node(package='jie_octomap', executable='map_package_manager', parameters=[dict(
            autoload_package_path=package_path)], output='screen'),
        Node(package='octo_planner', executable='d1_controller', parameters=[controller], output='screen'),
    ])
