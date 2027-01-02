import os
import sys
import yaml
from ament_index_python.packages import get_package_share_directory

try:
    from slam.fastdds_profile import prepare_fastdds_profile
except ImportError:
    _slam_src = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    if _slam_src not in sys.path:
        sys.path.insert(0, _slam_src)
    from slam.fastdds_profile import prepare_fastdds_profile

from launch import LaunchDescription, LaunchService
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node, PushRosNamespace
from launch_ros.descriptions import ComposableNode

ROSBRIDGE_TELEMETRY_TOPICS = (
    '/ros_robot_controller/battery',
    '/scan_raw',
    '/odom',
    '/odom_raw',
    '/amcl_pose',
    '/imu',
    '/map',
    '/tf',
    '/tf_static',
)
RUMI_CMD_VEL_TOPIC = '/rumi/cmd_vel'
RUMI_DRIVING_TOPICS = (
    '/rumi/cmd_vel',
    '/rumi/go_room',
    '/rumi/patrol',
    '/rumi/stop',
    '/rumi/nav_status',
)


def build_rosbridge_topics_glob(enable_rumi_driving: bool) -> str:
    """Return rosbridge topics_glob string (telemetry-only unless Rumi driving is enabled)."""
    topics = list(ROSBRIDGE_TELEMETRY_TOPICS)
    if enable_rumi_driving:
        topics.extend(RUMI_DRIVING_TOPICS)
    return '[' + ', '.join(f"'{t}'" for t in topics) + ']'


def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    map_name = LaunchConfiguration('map_name', default='house').perform(context)
    start_room = LaunchConfiguration('start_room', default='auto').perform(context)
    auto_localize = LaunchConfiguration('auto_localize', default='true').perform(context)
    charger_room = LaunchConfiguration('charger_room', default='study').perform(context)
    cmd_vel_timeout = float(LaunchConfiguration('cmd_vel_timeout', default='0.5').perform(context))
    enable_api = LaunchConfiguration('enable_api', default='true').perform(context)
    api_port = int(LaunchConfiguration('api_port', default='8090').perform(context))
    api_token = LaunchConfiguration('api_token', default=os.environ.get('TRACKMATE_API_TOKEN', '')).perform(context)
    enable_camera_stream = LaunchConfiguration('enable_camera_stream', default='true').perform(context)
    enable_local_camera = LaunchConfiguration('enable_local_camera', default='true').perform(context)
    camera_stream_port = int(LaunchConfiguration('camera_stream_port', default='8080').perform(context))
    camera_stream_address = LaunchConfiguration('camera_stream_address', default='0.0.0.0').perform(context)
    camera_rgb_only = LaunchConfiguration('camera_rgb_only', default='true').perform(context)
    enable_rosbridge = LaunchConfiguration('enable_rosbridge', default='true').perform(context)
    rosbridge_port = int(LaunchConfiguration('rosbridge_port', default='9090').perform(context))
    rosbridge_address = LaunchConfiguration('rosbridge_address', default='').perform(context)
    enable_rumi_driving = LaunchConfiguration('enable_rumi_driving', default='false').perform(context)
    rumi_driving_enabled = enable_rumi_driving.lower() == 'true'
    enable_safety_supervisor = LaunchConfiguration('enable_safety_supervisor', default='false').perform(context)
    patrol_dwell_sec = float(LaunchConfiguration('patrol_dwell_sec', default='20.0').perform(context))
    patrol_lookaround = LaunchConfiguration('patrol_lookaround', default='false').perform(context)
    patrol_lookaround_dwell_sec = float(
        LaunchConfiguration('patrol_lookaround_dwell_sec', default='40.0').perform(context)
    )
    use_joy = LaunchConfiguration('use_joy', default='false').perform(context)
    sim = LaunchConfiguration('sim', default='false').perform(context)
    master_name = LaunchConfiguration('master_name', default=os.environ.get('MASTER', '/')).perform(context)
    robot_name = LaunchConfiguration('robot_name', default=os.environ.get('HOST', '/')).perform(context)

    if compiled == 'True':
        slam_package_path = get_package_share_directory('slam')
    else:
        slam_package_path = '/home/ubuntu/ros2_ws/src/slam'

    map_yaml = os.path.join(slam_package_path, 'maps', f'{map_name}.yaml')
    rooms_yaml = os.path.join(slam_package_path, 'maps', 'house_rooms.yaml')
    patrol_policy_yaml = os.path.join(slam_package_path, 'config/rumi_patrol_policy.yaml')
    nav2_params_file = os.path.join(slam_package_path, 'config/explore_nav2_params.yaml')
    dwb_params_file = os.path.join(slam_package_path, 'config/explore_dwb_params.yaml')
    fastdds_profile = os.path.join(slam_package_path, 'config', 'fastdds_eth_only.xml')

    # Resolve initial AMCL pose: saved last pose (when start_room=auto) or named room from house_rooms.yaml
    last_pose_yaml = '/home/ubuntu/.trackmate_last_pose.yaml'
    init_x, init_y, init_yaw = 0.0, 0.0, 0.0
    if start_room.lower() == 'auto' and os.path.isfile(last_pose_yaml):
        try:
            with open(last_pose_yaml, 'r', encoding='utf-8') as f:
                pdata = yaml.safe_load(f) or {}
            init_x = float(pdata.get('x', 0.0))
            init_y = float(pdata.get('y', 0.0))
            init_yaw = float(pdata.get('yaw', 0.0))
        except Exception:
            pass
    elif os.path.isfile(rooms_yaml):
        with open(rooms_yaml, 'r', encoding='utf-8') as f:
            rdata = yaml.safe_load(f) or {}
        rooms = rdata.get('rooms', {})
        aliases = rdata.get('aliases', {})
        key = aliases.get(start_room.lower(), start_room.lower())
        if key in rooms:
            init_x = float(rooms[key]['x'])
            init_y = float(rooms[key]['y'])
            init_yaw = float(rooms[key].get('yaw', 0.0))

    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    loc_nodes = ['map_server', 'amcl']
    nav_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
        'velocity_smoother',
    ]

    # 1. Hardware drivers (controller + odom + IMU + EKF + sclidar)
    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_package_path, 'launch/include/robot.launch.py')
        ),
        launch_arguments={
            'sim': sim,
            'use_joy': use_joy,
            'enable_local_camera': enable_local_camera,
            'camera_rgb_only': camera_rgb_only,
            'master_name': master_name,
            'robot_name': robot_name,
        }.items(),
    )

    # 2. Nav2 component container
    nav2_container = Node(
        name='nav2_container',
        package='rclcpp_components',
        executable='component_container_isolated',
        parameters=[nav2_params_file, {'autostart': True}],
        arguments=['--ros-args', '--log-level', 'info'],
        remappings=remappings,
        output='screen',
    )

    # 3. Localization (frozen map_server + AMCL)
    localization_nodes = LoadComposableNodes(
        target_container='nav2_container',
        composable_node_descriptions=[
            ComposableNode(
                package='nav2_map_server',
                plugin='nav2_map_server::MapServer',
                name='map_server',
                parameters=[nav2_params_file, {'yaml_filename': map_yaml}],
                remappings=remappings,
            ),
            ComposableNode(
                package='nav2_amcl',
                plugin='nav2_amcl::AmclNode',
                name='amcl',
                parameters=[
                    nav2_params_file,
                    {
                        'set_initial_pose': True,
                        'initial_pose.x': init_x,
                        'initial_pose.y': init_y,
                        'initial_pose.yaw': init_yaw,
                    },
                ],
                remappings=remappings,
            ),
            ComposableNode(
                package='nav2_lifecycle_manager',
                plugin='nav2_lifecycle_manager::LifecycleManager',
                name='lifecycle_manager_localization',
                parameters=[{
                    'use_sim_time': sim == 'true',
                    'autostart': True,
                    'node_names': loc_nodes,
                }],
            ),
        ],
    )

    # 4. Navigation (Tank-tuned DWB + Navfn A* + behaviors + velocity smoother)
    navigation_nodes = LoadComposableNodes(
        target_container='nav2_container',
        composable_node_descriptions=[
            ComposableNode(
                package='nav2_controller',
                plugin='nav2_controller::ControllerServer',
                name='controller_server',
                parameters=[nav2_params_file, dwb_params_file],
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
            ),
            ComposableNode(
                package='nav2_smoother',
                plugin='nav2_smoother::SmootherServer',
                name='smoother_server',
                parameters=[nav2_params_file],
                remappings=remappings,
            ),
            ComposableNode(
                package='nav2_planner',
                plugin='nav2_planner::PlannerServer',
                name='planner_server',
                parameters=[nav2_params_file],
                remappings=remappings,
            ),
            ComposableNode(
                package='nav2_behaviors',
                plugin='behavior_server::BehaviorServer',
                name='behavior_server',
                parameters=[nav2_params_file],
                remappings=remappings,
            ),
            ComposableNode(
                package='nav2_bt_navigator',
                plugin='nav2_bt_navigator::BtNavigator',
                name='bt_navigator',
                parameters=[nav2_params_file],
                remappings=remappings,
            ),
            ComposableNode(
                package='nav2_waypoint_follower',
                plugin='nav2_waypoint_follower::WaypointFollower',
                name='waypoint_follower',
                parameters=[nav2_params_file],
                remappings=remappings,
            ),
            ComposableNode(
                package='nav2_velocity_smoother',
                plugin='nav2_velocity_smoother::VelocitySmoother',
                name='velocity_smoother',
                parameters=[nav2_params_file],
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')],
            ),
            ComposableNode(
                package='nav2_lifecycle_manager',
                plugin='nav2_lifecycle_manager::LifecycleManager',
                name='lifecycle_manager_navigation',
                parameters=[{
                    'use_sim_time': sim == 'true',
                    'autostart': True,
                    'node_names': nav_nodes,
                }],
            ),
        ],
    )

    watchdog_node = Node(
        package='slam',
        executable='cmd_vel_watchdog',
        name='cmd_vel_watchdog',
        output='screen',
        parameters=[{
            'timeout_sec': cmd_vel_timeout,
            'check_hz': 20.0,
            'zero_burst_count': 2,
        }],
    )

    env_actions = []
    if os.path.isfile(fastdds_profile) and 'FASTRTPS_DEFAULT_PROFILES_FILE' not in os.environ:
        rendered_profile = prepare_fastdds_profile(
            fastdds_profile,
            iface='eth0',
            out_path='/home/ubuntu/.trackmate_state/trackmate_fastdds_pi5.xml',
        )
        # Set both in the launch process env (inherited by deferred TimerAction
        # nodes outside GroupAction scope in ROS 2 Humble) and via LaunchActions.
        os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = rendered_profile
        os.environ['FASTDDS_DEFAULT_PROFILES_FILE'] = rendered_profile
        env_actions.extend([
            SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', rendered_profile),
            SetEnvironmentVariable('FASTDDS_DEFAULT_PROFILES_FILE', rendered_profile),
        ])
    group_actions = [
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        PushRosNamespace(robot_name),
        base_launch,
        TimerAction(period=4.0, actions=[watchdog_node]),
        TimerAction(period=6.0, actions=[nav2_container]),
        TimerAction(period=9.0, actions=[localization_nodes]),
        TimerAction(period=13.0, actions=[navigation_nodes]),
    ]

    if rumi_driving_enabled:
        rumi_guard_node = Node(
            package='slam',
            executable='rumi_cmd_vel_guard',
            name='rumi_cmd_vel_guard',
            output='screen',
            parameters=[{
                'max_linear_x': 0.15,
                'max_angular_z': 0.40,
                'timeout_sec': cmd_vel_timeout,
                'max_rate_hz': 10.0,
                'check_hz': 20.0,
                'zero_burst_count': 2,
            }],
        )
        rumi_room_nav_node = Node(
            package='slam',
            executable='rumi_room_nav_guard',
            name='rumi_room_nav_guard',
            output='screen',
            parameters=[{
                'rooms_yaml': rooms_yaml,
                'map_yaml': map_yaml,
                'patrol_policy_yaml': patrol_policy_yaml,
                'api_status_url': f'http://127.0.0.1:{api_port}/api/status',
                'battery_stale_sec': 15.0,
                'status_stale_sec': 15.0,
                'status_heartbeat_sec': 1.0,
                'patrol_dwell_sec': patrol_dwell_sec,
                'patrol_retry_wait_sec': 30.0,
                'patrol_no_progress_sec': 30.0,
                'patrol_leg_timeout_sec': 90.0,
                'patrol_min_start_pct': 40,
                'patrol_abort_pct': 20,
                'patrol_auto_enabled': False,
                'patrol_lookaround': patrol_lookaround.lower() == 'true',
                'patrol_lookaround_dwell_sec': patrol_lookaround_dwell_sec,
                'patrol_lookaround_steps': 4,
                'patrol_lookaround_settle_sec': 4.0,
                'patrol_lookaround_angular_z': 0.38,
                'patrol_lookaround_turn_max_sec': 6.0,
                'patrol_lookaround_max_uncertainty_m': 0.75,
                'control_hz': 5.0,
            }],
        )
        group_actions.append(TimerAction(period=4.5, actions=[rumi_guard_node]))
        group_actions.append(TimerAction(period=9.5, actions=[rumi_room_nav_node]))

    if enable_camera_stream.lower() == 'true':
        video_server_node = Node(
            package='web_video_server',
            executable='web_video_server',
            name='web_video_server',
            output='screen',
            parameters=[{
                'port': camera_stream_port,
                'address': camera_stream_address,
                'default_stream_type': 'mjpeg',
                'ros_threads': 2,
            }],
        )
        group_actions.append(TimerAction(period=8.0, actions=[video_server_node]))

    if enable_rosbridge.lower() == 'true':
        # Stage 2 telemetry allowlist (plus /rumi/cmd_vel ONLY when enable_rumi_driving:=true).
        # Raw velocity paths (/cmd_vel, /controller/cmd_vel, /app/cmd_vel, /ros_robot_controller/set_motor),
        # robot control services, and params stay blocked exactly as in f68d62f.
        rosbridge_topics_glob = build_rosbridge_topics_glob(rumi_driving_enabled)
        rosbridge_services_glob = "['/rosapi/*']"
        rosbridge_params_glob = "['/__none__']"

        rosbridge_node = Node(
            package='rosbridge_server',
            executable='rosbridge_websocket',
            name='rosbridge_websocket',
            output='screen',
            parameters=[{
                'port': rosbridge_port,
                'address': rosbridge_address,
                'topics_glob': rosbridge_topics_glob,
                'services_glob': rosbridge_services_glob,
                'params_glob': rosbridge_params_glob,
            }],
        )
        rosapi_node = Node(
            package='rosapi',
            executable='rosapi_node',
            name='rosapi',
            output='screen',
            parameters=[{
                'topics_glob': rosbridge_topics_glob,
                'services_glob': rosbridge_services_glob,
                'params_glob': rosbridge_params_glob,
            }],
        )
        group_actions.append(TimerAction(period=10.0, actions=[rosbridge_node, rosapi_node]))

    if enable_api.lower() == 'true':
        api_node = Node(
            package='slam',
            executable='trackmate_api',
            name='trackmate_api',
            output='screen',
            parameters=[{
                'port': api_port,
                'api_token': api_token,
                'rooms_yaml': rooms_yaml,
                'map_yaml': map_yaml,
                'last_pose_yaml': last_pose_yaml,
                'auto_localize': auto_localize.lower() == 'true',
                'charger_room': charger_room,
            }],
        )
        group_actions.append(TimerAction(period=15.0, actions=[api_node]))

    if enable_safety_supervisor.lower() == 'true':
        safety_node = Node(
            package='trackmate_safety',
            executable='safety_supervisor',
            name='safety_supervisor',
            output='screen',
        )
        group_actions.append(TimerAction(period=16.0, actions=[safety_node]))

    bringup_group = GroupAction(actions=group_actions)

    return env_actions + [
        DeclareLaunchArgument('map_name', default_value='house'),
        DeclareLaunchArgument('start_room', default_value='auto'),
        DeclareLaunchArgument('auto_localize', default_value='true'),
        DeclareLaunchArgument('charger_room', default_value='study'),
        DeclareLaunchArgument('cmd_vel_timeout', default_value='0.5'),
        DeclareLaunchArgument('enable_api', default_value='true'),
        DeclareLaunchArgument('api_port', default_value='8090'),
        DeclareLaunchArgument('api_token', default_value=os.environ.get('TRACKMATE_API_TOKEN', '')),
        DeclareLaunchArgument('enable_camera_stream', default_value='true'),
        DeclareLaunchArgument('enable_local_camera', default_value='true'),
        DeclareLaunchArgument('camera_stream_port', default_value='8080'),
        DeclareLaunchArgument('camera_stream_address', default_value='0.0.0.0'),
        DeclareLaunchArgument('camera_rgb_only', default_value='true'),
        DeclareLaunchArgument('enable_rosbridge', default_value='true'),
        DeclareLaunchArgument('rosbridge_port', default_value='9090'),
        DeclareLaunchArgument('rosbridge_address', default_value=''),
        DeclareLaunchArgument('enable_rumi_driving', default_value='false'),
        DeclareLaunchArgument('enable_safety_supervisor', default_value='false'),
        DeclareLaunchArgument('patrol_dwell_sec', default_value='20.0'),
        DeclareLaunchArgument('patrol_lookaround', default_value='false'),
        DeclareLaunchArgument('patrol_lookaround_dwell_sec', default_value='40.0'),
        DeclareLaunchArgument('use_joy', default_value='false'),
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('master_name', default_value=master_name),
        DeclareLaunchArgument('robot_name', default_value=robot_name),
        bringup_group,
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=launch_setup)])


if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
