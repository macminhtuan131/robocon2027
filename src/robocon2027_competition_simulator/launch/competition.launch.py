#!/usr/bin/env python3
"""Staged launch for a two-robot Gazebo / ROS 2 Lyrical competition."""

from math import pi
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,

    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
    TimerAction,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node, PushROSNamespace


CONTROLLERS = (
    'joint_state_broadcaster',
    'diff_drive_controller',
    'lift_position_controller',
    'gripper_position_controller',
)


def make_robot(ns, x, y, z, yaw, color, package_share, *,
               transfer_demo, tower_builder=False, mustika_demo=False,
               match_contacts=False, controller_file=None):
    """Create one robot's nodes. Controller spawners are launched sequentially."""
    xacro_file = os.path.join(
        package_share, 'urdf', 'competition_robot.urdf.xacro'
    )
    controller_profile = 'tower_builder' if tower_builder else ns
    controller_file = controller_file or os.path.join(
        package_share, 'config', f'controllers_{controller_profile}.yaml')
    controller_names = CONTROLLERS
    if tower_builder:
        controller_names += ('wrist_position_controller', 'climber_position_controller')

    robot_description = Command([
        'xacro ', xacro_file,
        ' prefix:=', ns, '/',
        ' robot_ns:=', ns,
        ' robot_color:=', color,
        ' transfer_imu:=', str(transfer_demo or tower_builder or mustika_demo).lower(),
        ' tower_builder:=', str(tower_builder).lower(),
        ' mustika_camera:=', str(mustika_demo).lower(),
        ' controller_file:=', controller_file,
        ' match_contacts:=', str(match_contacts).lower(),
    ])

    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=ns,
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        name=f'{ns}_spawn',
        arguments=[
            '-name', ns,
            '-topic', f'/{ns}/robot_description',
            '-x', str(x),
            '-y', str(y),
            '-z', str(z),
            '-Y', str(yaw),
        ],
        output='screen',
    )

    # Bridge the absolute Gazebo topic to the same absolute ROS topic.
    # This avoids relying on namespace-relative remapping for sensor data.
    bridge_arguments = [f'/{ns}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan']
    if transfer_demo or tower_builder or mustika_demo:
        bridge_arguments.append(f'/{ns}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU')
    if tower_builder or mustika_demo:
        bridge_arguments.append(
            f'/{ns}/builder_camera@ros_gz_interfaces/msg/LogicalCameraImage[gz.msgs.LogicalCameraImage'
        )
    if tower_builder:
        bridge_arguments.append(f'/{ns}/builder_altimeter@ros_gz_interfaces/msg/Altimeter[gz.msgs.Altimeter')
    scan_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name=f'{ns}_scan_bridge',
        arguments=bridge_arguments,
        output='screen',
    )

    spawners = []
    for controller in controller_names:
        spawners.append(Node(
            package='controller_manager',
            executable='spawner',
            namespace=ns,
            name=f'spawner_{controller}',
            arguments=[
                controller,
                '--controller-manager', f'/{ns}/controller_manager',
                '--param-file', controller_file,
                '--controller-manager-timeout', '120',
                *(['--switch-timeout', '30', '--service-call-timeout', '40']
                  if match_contacts else []),
            ],
            output='screen',
        ))

    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        namespace=ns,
        name='slam_toolbox',
        output='screen',
        parameters=[
            os.path.join(package_share, 'config', 'slam.yaml'),
            {
                'use_sim_time': True,
                'map_frame': f'{ns}/map',
                'odom_frame': f'{ns}/odom',
                'base_frame': f'{ns}/base_footprint',
                'scan_topic': 'scan',
            },
        ],
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
            ('/map', f'/{ns}/map'),
            ('/map_metadata', f'/{ns}/map_metadata'),
        ],
    )

    slam_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        namespace=ns,
        name='lifecycle_manager_slam',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'bond_timeout': 10.0,
            'node_names': ['slam_toolbox'],
        }],
    )

    nav2_launch_file = os.path.join(
        get_package_share_directory('nav2_bringup'),
        'launch', 'navigation_launch.py',
    )
    nav2 = GroupAction([
        PushROSNamespace(ns),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch_file),
            launch_arguments={
                'namespace': ns,
                'use_sim_time': 'True',
                'autostart': 'True',
                'params_file': os.path.join(
                    package_share, 'config', f'nav2_{ns}.yaml'
                ),
                'use_composition': 'False',
                # Do not respawn a node that repeatedly segfaults; expose the
                # original error instead of creating a rapid crash/restart loop.
                'use_respawn': 'False',
            }.items(),
        ),
    ])

    return {
        'namespace': ns,
        'state_publisher': state_publisher,
        'spawn': spawn,
        'scan_bridge': scan_bridge,
        'spawners': spawners,
        'controller_names': controller_names,
        'slam': slam,
        'slam_manager': slam_lifecycle_manager,
        'nav2': nav2,
    }
    
def configure_launch(context):
    transfer_demo = LaunchConfiguration('transfer_demo').perform(context).lower() == 'true'
    tower_mode = LaunchConfiguration('tower_demo').perform(context).lower()
    if tower_mode not in ('false', 'true', 'l1', 'l2'):
        raise RuntimeError('tower_demo accepts false, true, l1 or l2.')
    tower_demo = tower_mode != 'false'
    mustika_demo = LaunchConfiguration('mustika_demo').perform(context).lower() == 'true'
    timed_match = LaunchConfiguration('timed_match').perform(context).lower() == 'true'
    automatic_modes = sum((transfer_demo, tower_demo, mustika_demo, timed_match))
    if automatic_modes > 1:
        raise RuntimeError('Choose one of transfer_demo, tower_demo, mustika_demo and timed_match.')
    if automatic_modes and any(
        LaunchConfiguration(option).perform(context).lower() == 'true'
        for option in ('start_slam', 'start_navigation')
    ):
        raise RuntimeError('Automatic modes use dedicated robot controllers. Disable SLAM and Nav2.')
    package_share = get_package_share_directory('robocon2027_competition_simulator')
    world_file = os.path.join(
        package_share, 'worlds', 'robocon2027_arena.sdf'
    )
    # =========================================================
    # set_env_action
    # =========================================================
    # 1. Định nghĩa đường dẫn tới thư mục models của bạn
    # Sử dụng os.path.expanduser('~') để thay thế cho dấu '~' trong Python
    models_path = os.path.join(package_share, 'models')

    # Nếu hệ thống đã có sẵn biến GZ_SIM_RESOURCE_PATH, ta sẽ cộng chuỗi nối tiếp nó
    current_gz_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    if current_gz_path:
        full_gz_path = f"{models_path}:{current_gz_path}"
    else:
        full_gz_path = models_path

    # 2. Tạo hành động cấu hình biến môi trường cho Gazebo
    set_env_action = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH', 
        value=full_gz_path
    )
    
    arena_directory = None
    if tower_demo or mustika_demo:
        from tempfile import TemporaryDirectory
        from robocon2027_competition_simulator import mustika_layout, tower_layout

        layout = mustika_layout if mustika_demo else tower_layout
        arena_directory = TemporaryDirectory(prefix='robocon-practice-')
        practice_world = os.path.join(arena_directory.name, 'practice.sdf')
        layout.write_practice_world(world_file, practice_world)
        world_file = practice_world

    robot1_start = (-5.15, -5.15, 0.0, 0.0)
    robot2_start = (5.15, -5.15, 0.0, pi)
    robot2_color = LaunchConfiguration('robot2_color')
    if transfer_demo:
        from robocon2027_competition_simulator.transfer_demo import BR_START, TR_START
        robot1_start, robot2_start = TR_START, BR_START
        robot2_color = 'red'
    elif tower_demo:
        robot2_start = tower_layout.CLIMB_START if tower_mode == 'l2' else tower_layout.BUILDER_START
        robot2_color = 'red'
    elif mustika_demo:
        robot1_start, robot2_start = mustika_layout.TR_START, mustika_layout.BR_START
        robot2_color = 'red'
    robot1_x, robot1_y, _, robot1_yaw = robot1_start
    robot2_x, robot2_y, _, robot2_yaw = robot2_start
    robot1 = make_robot(
        'robot1', *robot1_start, LaunchConfiguration('robot1_color'), package_share,
        transfer_demo=transfer_demo, mustika_demo=mustika_demo,
    )
    robot2 = make_robot(
        'robot2', *robot2_start, robot2_color, package_share,
        transfer_demo=transfer_demo, tower_builder=tower_demo or mustika_demo,
        mustika_demo=mustika_demo,
    )
    robots = (robot1, robot2)
    if timed_match:
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from robocon2027_competition_simulator.match_strategy import TEAMS, start_pose

        arena_directory = TemporaryDirectory(prefix='robocon-match-')
        config_dir = Path(package_share) / 'config'
        robots = []
        for team, pair in TEAMS.items():
            for role, namespace in zip(('transporter', 'builder'), pair):
                builder = role == 'builder'
                template = config_dir / ('controllers_tower_builder.yaml' if builder else 'controllers_robot1.yaml')
                template_namespace = 'robot2' if builder else 'robot1'
                profile = Path(arena_directory.name) / f'{namespace}.yaml'
                profile.write_text(template.read_text().replace(template_namespace, namespace))
                robots.append(make_robot(
                    namespace, *start_pose(team, role), team, package_share,
                    transfer_demo=True, tower_builder=builder, mustika_demo=not builder,
                    match_contacts=True, controller_file=str(profile),
                ))

    # Launch Gazebo directly so ROS launch can signal it on shutdown.
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-v', '2', world_file],
        name='gazebo',
        output='screen',
        on_exit=Shutdown(reason='Gazebo exited'),
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
    )
    competition_manager = Node(
        package='robocon2027_competition_simulator',
        executable='competition_manager',
        name='competition_manager',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'match_duration_sec': 180.0,
        }],
    )
    odom_tf_splitter = Node(
    package='robocon2027_competition_simulator',
    executable='odom_tf_splitter',
    name='odom_tf_splitter',
    output='screen',
    parameters=[
        {'use_sim_time': True}
        ]   
    )
    # This node ONLY reads the two isolated TF trees and publishes
    # a visualization copy on /tf_viz and /tf_static_viz.
    # It does not publish to /tf or /tf_static.
    tf_aggregator = Node(
        package='robocon2027_competition_simulator',
        executable='tf_aggregator',
        name='tf_aggregator',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            # Visualization-only anchors: map frames are placed at the
            # corresponding initial Gazebo spawn poses.
            'robot1_map_x': robot1_x,
            'robot1_map_y': robot1_y,
            'robot1_map_yaw': robot1_yaw,
            'robot2_map_x': robot2_x,
            'robot2_map_y': robot2_y,
            'robot2_map_yaw': robot2_yaw,
        }]
    )

    match_nodes = [competition_manager]
    if transfer_demo:
        match_nodes = [
            Node(package='robocon2027_competition_simulator',
                 executable='transfer_referee', output='screen',
                 parameters=[{'use_sim_time': True}]),
            *[
                Node(package='robocon2027_competition_simulator',
                     executable='transfer_robot', name=f'{role}_demo', output='screen',
                     parameters=[{'role': role, 'use_sim_time': True}])
                for role in ('transporter', 'builder')
            ],
        ]

    elif tower_demo:
        match_nodes = [
            Node(package='robocon2027_competition_simulator', executable='tower_builder',
                 output='screen', parameters=[{'use_sim_time': True,
                                               'exercise': 'full' if tower_mode == 'true' else tower_mode}]),
        ]
    elif mustika_demo:
        match_nodes = [
            Node(package='robocon2027_competition_simulator', executable=executable,
                 output='screen', parameters=[{'use_sim_time': True}])
            for executable in ('mustika_referee', 'mustika_transporter', 'mustika_builder')
        ]
    elif timed_match:
        match_nodes = [
            Node(package='robocon2027_competition_simulator', executable='match_referee',
                 output='screen', parameters=[{'use_sim_time': True}]),
            *[
                Node(package='robocon2027_competition_simulator', executable='match_strategy',
                     name=f'{team}_match_{role}', arguments=[team, role], output='screen',
                     parameters=[{'use_sim_time': True}])
                for team in TEAMS for role in ('transporter', 'builder')
            ],
        ]

    # Wait for each robot's final controller before starting strategies.
    ready_robots = set()

    def robot_ready_callback(robot_name):
        def _on_exit(event, context):
            if event.returncode != 0:
                return [LogInfo(
                    msg=f'[{robot_name}] controller spawner failed '
                        f'(exit code {event.returncode}); stopping staged startup.'
                )]

            ready_robots.add(robot_name)
            if len(ready_robots) < len(robots):
                return [LogInfo(
                    msg=f'[{robot_name}] controllers ready. Waiting for remaining robots.'
                )]

            actions = [
                LogInfo(msg='All robots are spawned and their controllers are active.'),
                *match_nodes,
            ]
            if not timed_match:
                actions.extend((odom_tf_splitter, tf_aggregator))
                # Start SLAM independently from Nav2
            if LaunchConfiguration('start_slam').perform(context).lower() == 'true':
                actions.append(TimerAction(
                period=2.0,
                actions=[robot1['slam'], robot2['slam']]
                 ))
                # Start lifecycle managers only after the SLAM processes exist.
                actions.append(TimerAction(
                period=5.0,
                actions=[
                robot1['slam_manager'], robot2['slam_manager']
                ]
                ))
             # Start Nav2 only when requested
            if LaunchConfiguration('start_navigation').perform(context).lower() == 'true':
                actions.append(TimerAction(
                period=13.0,
                actions=[robot1['nav2'], robot2['nav2']]
                ))
            return actions
        return _on_exit

    event_handlers = []
    if arena_directory is not None:
        def clean_practice_world(_context):
            arena_directory.cleanup()

        event_handlers.append(RegisterEventHandler(OnShutdown(
            on_shutdown=OpaqueFunction(function=clean_practice_world),
        )))
    for robot in robots:
        ns = robot['namespace']
        spawners = robot['spawners']

        # Spawn the entity first. Only after ros_gz_sim/create exits
        # successfully do we start the sensor bridge and first controller.
        def after_spawn(event, context, scan_bridge=robot['scan_bridge'],
                        first_spawner=spawners[0], robot_name=ns):
            if event.returncode != 0:
                return [LogInfo(
                    msg=f'[{robot_name}] Gazebo spawn failed '
                        f'(exit code {event.returncode}); controller startup skipped.'
                )]
            return [
                scan_bridge,
                TimerAction(period=1.0, actions=[first_spawner]),
            ]

        event_handlers.append(RegisterEventHandler(OnProcessExit(
            target_action=robot['spawn'],
            on_exit=after_spawn,
        )))

        # Serialize controller loading for each controller_manager.
        for index in range(len(spawners) - 1):
            current_spawner = spawners[index]
            next_spawner = spawners[index + 1]
            controller_name = robot['controller_names'][index]

            def next_controller(event, context, next_action=next_spawner,
                                robot_name=ns, current_name=controller_name):
                if event.returncode != 0:
                    return [LogInfo(
                        msg=f'[{robot_name}] {current_name} failed '
                            f'(exit code {event.returncode}); remaining controllers skipped.'
                    )]
                return [TimerAction(period=0.5, actions=[next_action])]

            event_handlers.append(RegisterEventHandler(OnProcessExit(
                target_action=current_spawner,
                on_exit=next_controller,
            )))

        # The last spawner is the readiness signal for this robot.
        event_handlers.append(RegisterEventHandler(OnProcessExit(
            target_action=spawners[-1],
            on_exit=robot_ready_callback(ns),
        )))

    return [
        set_env_action,
        gazebo,
        clock_bridge,
        *(robot['state_publisher'] for robot in robots),
        # Give robot_state_publisher time to publish robot_description before spawn.
        TimerAction(
            period=3.0,
            actions=[robot['spawn'] for robot in robots],
        ),
        *event_handlers,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'start_slam',
            default_value='false',
            description='Start SLAM Toolbox'
        ),
        DeclareLaunchArgument(
            'start_navigation', default_value='false',
            description='Start SLAM Toolbox and Nav2 after both robots are ready',
        ),
        DeclareLaunchArgument(
            'robot1_color', default_value='red',
            description='Robot 1 body color',
        ),
        DeclareLaunchArgument(
            'robot2_color', default_value='blue',
            description='Robot 2 body color',
        ),
        DeclareLaunchArgument(
            'transfer_demo', default_value='false',
            description='Run a red-team Earth Block handover with prepositioned robots',
        ),
        DeclareLaunchArgument(
            'tower_demo', default_value='false',
            description='Tower practice: true for the full course, l1 for stacking, l2 for climb and flip',
        ),
        DeclareLaunchArgument(
            'mustika_demo', default_value='false',
            description='Practice the red-team Mustika mission from two completed towers',
        ),
        DeclareLaunchArgument(
            'timed_match', default_value='false',
            description='Run a three-minute red versus blue field trial with four robots',
        ),
        OpaqueFunction(function=configure_launch),
    ])
