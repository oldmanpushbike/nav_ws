"""Original jie planner/controller with a workbench-selected paired package."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
import sys
from launch.substitutions import LaunchConfiguration, PythonExpression, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
import yaml


def _scan_nodes(context):
    """仅当 controller_mode==scan 时构造 SCAN 节点。

    launch_ros.actions.Node 在构造时就会解析 package 名，即使 condition 为假。
    SCAN 装在 SCAN-Planner/install 下，d1 模式下工作台并未 source 该前缀，
    因此必须延迟到 OpaqueFunction 里创建。
    """
    mode = LaunchConfiguration('controller_mode').perform(context)
    if mode != 'scan':
        return []

    scan_adapter_share = get_package_share_directory('scan_adapter')
    try:
        get_package_share_directory('scan_planner')
    except Exception as exc:                          # noqa: BLE001
        raise RuntimeError(
            '\n'
            '=============================================================\n'
            'controller_mode:=scan 需要 SCAN-Planner 环境。\n'
            '请按以下顺序 source 后再启动：\n'
            '  source /opt/ros/jazzy/setup.bash\n'
            '  source install/setup.bash\n'
            '  source SCAN-Planner/install/setup.bash\n'
            '详细步骤见 docs/project/12-scan-integration.md \n'
            '-------------------------------------------------------------\n'
            '若只想用内置控制器，改用 controller_mode:=d1\n'
            '============================================================='
        ) from exc

    cloud_topic = LaunchConfiguration('scan_cloud_topic').perform(context)
    return [
        Node(package='scan_adapter', executable='tf_to_odometry_node',
             name='tf_to_odometry', output='screen',
             parameters=[dict(map_frame='map', body_frame='body',
                              sensor_frame='livox_frame',
                              body_pose_topic='/body_pose',
                              sensor_pose_topic='/sensor_pose')]),
        Node(package='scan_adapter', executable='path_relay_node',
             name='path_relay', output='screen',
             parameters=[dict(input_path='/planned_path',
                              output_path='/initial_path',
                              republish_period=1.0)]),
        Node(package='scan_planner', executable='scan_planner_node',
             name='scan_planner_node', output='screen',
             parameters=[str(Path(scan_adapter_share)/'config/scan_planner_go2w.yaml')],
             remappings=[('body_pose', '/body_pose'), ('sensor_pose', '/sensor_pose'),
                         ('cloud', cloud_topic), ('initial_path', '/initial_path')]),
        Node(package='scan_planner', executable='closed_loop_controller',
             name='closed_loop_controller', output='screen',
             parameters=[str(Path(scan_adapter_share)/'config/scan_controller_go2w.yaml')],
             remappings=[('body_pose', '/body_pose'),
                         ('planning/bspline', '/planning/bspline'),
                         ('cmd_vel', '/cmd_vel')]),
    ]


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
        # 控制器：d1（内置纯追踪，默认）或 scan（SCAN 实时避障）
        # scan 需要额外 source SCAN-Planner/install，见文档 12-scan-integration.md
        DeclareLaunchArgument('controller_mode', default_value='d1'),
        DeclareLaunchArgument('scan_cloud_topic', default_value='/cloud_registered_body'),
        # 控制器选择：d1（内置纯追踪）或 scan（SCAN 实时避障）
        # 两者都发布 /cmd_vel，不能同时启动。
        DeclareLaunchArgument('controller_mode', default_value='d1'),
        DeclareLaunchArgument('scan_cloud_topic', default_value='/cloud_registered_body'),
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
        Node(package='octo_planner', executable='d1_controller', parameters=[controller],
             output='screen',
             condition=IfCondition(PythonExpression([
                 "'", LaunchConfiguration('controller_mode'), "' == 'd1'"]))),
        # SCAN 节点延迟构造：避免 d1 模式下解析 scan_planner 包名
        OpaqueFunction(function=_scan_nodes),
    ])
