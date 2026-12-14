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
    if mode not in ('scan', 'unified_scan'):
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
                              sensor_frame='body' if mode == 'unified_scan' else 'livox_frame',
                              tracking_odom_frame='camera_init' if mode == 'unified_scan' and
                                  LaunchConfiguration('scan_drive').perform(context).lower() == 'true' else '',
                              body_pose_topic='/body_pose',
                              sensor_pose_topic='/sensor_pose')]),
        Node(package='scan_adapter', executable='path_relay_node',
             name='path_relay', output='screen',
             parameters=[dict(input_path='/planned_path',
                              output_path='/initial_path',
                              repeat_count=1 if mode == 'unified_scan' else 5)]),
        Node(package='scan_planner', executable='scan_planner_node',
             name='scan_planner_node', output='screen',
             parameters=[str(Path(scan_adapter_share)/'config/scan_planner_go2w.yaml'),
                         *([{'grid_map.need_extrinsic': False,
                             'fsm.thresh_replan': 0.60}] if mode == 'unified_scan' else [])],
             remappings=[('body_pose', '/body_pose'), ('sensor_pose', '/sensor_pose'),
                         ('cloud', cloud_topic), ('initial_path', '/initial_path')]),
    ]


def _unified_nodes(context):
    """统一控制器 + 轨迹适配器。

    adapter 的 source 由 controller_mode 决定：
      unified      -> path    （全局 A* 折线）
      unified_scan -> bspline （SCAN 局部规划）
      其它模式     -> 不启动
    """
    mode = LaunchConfiguration('controller_mode').perform(context)
    if mode not in ('unified', 'unified_scan'):
        return []

    source = 'bspline' if mode == 'unified_scan' else 'path'
    share = get_package_share_directory('go2w_nav_controller')
    cruise = float(LaunchConfiguration('cruise_speed').perform(context))
    motion_test = LaunchConfiguration('motion_test').perform(context).lower() == 'true'
    scan_drive = mode == 'unified_scan' and LaunchConfiguration('scan_drive').perform(context).lower() == 'true'
    direct_drive = mode == 'unified' and LaunchConfiguration('direct_drive').perform(context).lower() == 'true'

    return [
        Node(package='go2w_nav_controller', executable='trajectory_adapter_node',
             name='trajectory_adapter', output='screen',
             parameters=[str(Path(share)/'config/adapter.yaml'),
                         dict(source=source, cruise_speed=min(cruise, 0.12) if motion_test else cruise)]),
        Node(package='go2w_nav_controller', executable='trajectory_controller_node',
             name='trajectory_controller', output='screen',
             remappings=[('/cmd_vel', '/workbench/motion/cmd_vel'),
                         ('/go2w_cmd_enabled', '/workbench/motion/go2w_cmd_enabled'),
                         ('/navigation/localization_valid', '/workbench/motion/localization_valid')]
                         if motion_test or scan_drive or direct_drive else [],
             parameters=[str(Path(share)/'config/controller.yaml'),
                         dict(scan_execution_feedback=(mode == 'unified_scan'),
                              preview_only=(mode == 'unified_scan' and not scan_drive),
                              **({'allow_manual_override': False, 'localization_timeout': 0.3,
                                  'allow_retained_path': True,
                                  'tracking_odom_frame': 'camera_init',
                                  'direct_line_tracking': True,
                                  'trace_tracking': True} if direct_drive else {}),
                              **({'allow_manual_override': False, 'localization_timeout': 0.3,
                                  'tracking_odom_frame': 'camera_init', 'scan_forward_tracking': True,
                                  'trace_tracking': True,
                                  'trajectory_timeout': float(LaunchConfiguration(
                                      'scan_trajectory_timeout').perform(context))} if scan_drive else {}),
                              **({'allow_manual_override': False, 'max_vx': 0.12,
                                  'max_vy': 0.04, 'max_vyaw': 0.25} if motion_test else {}))]),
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
        # 控制器模式：
        #   unified（默认）= go2w_nav_controller，三种场景共用一套跟踪逻辑
        #   d1             = 旧的 octo_planner/d1_controller（回退用）
        #   scan           = 旧的 SCAN closed_loop_controller（回退用，
        #                    需额外 source SCAN-Planner/install）
        DeclareLaunchArgument('controller_mode', default_value='unified'),
        DeclareLaunchArgument('scan_cloud_topic', default_value='/cloud_registered_body'),
        DeclareLaunchArgument('cruise_speed', default_value='0.35'),
        DeclareLaunchArgument('motion_test', default_value='false'),
        DeclareLaunchArgument('scan_drive', default_value='false'),
        DeclareLaunchArgument('direct_drive', default_value='false'),
        DeclareLaunchArgument('scan_trajectory_timeout', default_value='5.0'),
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
        # SCAN 规划节点（仅 scan / unified+bspline 模式需要）
        OpaqueFunction(function=_scan_nodes),
        # 统一控制器（默认）：接管 /cmd_vel
        OpaqueFunction(function=_unified_nodes),
    ])
