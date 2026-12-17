"""Nav2 adapter launch."""

import os

from arena_rclpy_mixins.launch_argument import LaunchArgument
from arena_bringup.substitutions import YAMLFileSubstitution, YAMLReplaceSubstitution
from arena_robots.nav2 import nav2_cfg, nav2_parameter_file, nav2_substitutions
from launch import LaunchDescription, SomeSubstitutionsType
from launch.actions import GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node, SetRemap
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


MAPPING_MODES = ('static', 'slam')  # static = the env's map server, slam = built from the lidar while driving


def generate_launch_description():
    ld_items = []
    LaunchArgument.auto_append(ld_items)

    LaunchArgument('robot', description='Robot model name.')
    arena_env_node = LaunchArgument('arena_env_node', default_value='', description='Name of the env node whose map and services the robot uses.')
    env_namespace = LaunchArgument('env_namespace', default_value='', description='ROS namespace of the env the robot belongs to.')
    namespace = LaunchArgument('namespace', description='ROS namespace of the robot.')
    frame = LaunchArgument('frame', description='Frame prefix of the robot.')
    base_frame = LaunchArgument('base_frame', description='Base link frame of the robot.')
    use_sim_time = LaunchArgument('use_sim_time', description='Whether nodes follow the simulator clock.')
    global_planner = LaunchArgument('global_planner', description='Nav2 global planner kind.')
    local_planner = LaunchArgument('local_planner', description='Nav2 controller kind.')
    inter_planner = LaunchArgument('inter_planner', description='Nav2 inter planner kind.')
    train_mode = LaunchArgument('train_mode', default_value='false', description='Whether the robot is driven by a DRL agent in training (true or false).')
    planner_only = LaunchArgument('planner_only', default_value='false', description='Run only the global planner.')
    sensors_json = LaunchArgument('sensors_json', description='JSON list of the robot sensor specs used to derive the costmap observation sources.')
    params_overlay = LaunchArgument('params_overlay', default_value='', description='Nav2 params overlay, a path or an overlay name (empty = none).')
    agent = LaunchArgument('agent', default_value='', description='Name of the DRL agent directory the controller loads weights from.')
    mapping = LaunchArgument('mapping', default_value='static', description='Map source: static = the env map server, slam = built from the lidar while driving.')
    mobile_caps = LaunchArgument('mobile_caps', description='Path of the effective mobile cap file the nav2 parameters derive from.')
    scan_topic = LaunchArgument('scan_topic', default_value='', description='Laserscan topic of the SLAM mapper (empty = none).')

    substitutions = nav2_substitutions(
        namespace=namespace.substitution,
        frame=frame.substitution,
        base_frame=base_frame.substitution,
        arena_env_node=arena_env_node.substitution,
        env_namespace=env_namespace.substitution,
        global_planner=global_planner.substitution,
        local_planner=local_planner.substitution,
        inter_planner=inter_planner.substitution,
        mapping=mapping.substitution,
        scan_topic=scan_topic.substitution,
        mobile_caps=mobile_caps.substitution,
        sensors_json=sensors_json.substitution,
        params_overlay=params_overlay.substitution,
    )

    slam_params = ParameterFile(
        RewrittenYaml(
            source_file=YAMLReplaceSubstitution(obj=YAMLFileSubstitution(nav2_cfg('slam.yaml')), substitutions=YAMLFileSubstitution(substitutions)),
            root_key=namespace.substitution,
            param_rewrites={'use_sim_time': use_sim_time.substitution},
            convert_types=True,
        ),
        allow_substs=True,
    )

    nav2_configured_params = nav2_parameter_file(substitutions, namespace=namespace.substitution, use_sim_time=use_sim_time.substitution, params_overlay=params_overlay.substitution)

    full_lifecycle_nodes = ['controller_server', 'smoother_server', 'planner_server', 'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother', 'collision_monitor', 'collision_detector']

    def launch_setup(context, *args, **kwargs):
        tgn = arena_env_node.substitution.perform(context)
        is_planner_only = planner_only.substitution.perform(context).lower() == 'true'
        is_train_mode = train_mode.substitution.perform(context).lower() == 'true'
        mapping_mode = mapping.substitution.perform(context)
        if mapping_mode not in MAPPING_MODES:
            raise ValueError(f"mapping {mapping_mode!r} is none of {', '.join(MAPPING_MODES)}")
        slam = mapping_mode == 'slam'
        if slam and not scan_topic.substitution.perform(context):
            raise ValueError('mapping:=slam needs a laserscan sensor on the robot')
        remappings: list[tuple[SomeSubstitutionsType, SomeSubstitutionsType]] = [
            ('map_server', '/map_server'),
        ]
        if tgn and not slam:
            remappings.append(('map', PathJoinSubstitution([tgn, 'map'])))

        planner_server_node = Node(package='nav2_planner', executable='planner_server', name='planner_server', output='screen', parameters=[nav2_configured_params])

        if is_planner_only:
            lifecycle_nodes = ['planner_server']
            nav2_nodes = [planner_server_node]
        else:
            lifecycle_nodes = full_lifecycle_nodes
            # cmd_vel chain: controller -> cmd_vel_nav -> smoother -> cmd_vel_smoothed <- behaviors
            #                cmd_vel_smoothed -> collision_monitor -> cmd_vel_monitored -> twist_unstamper -> cmd_vel (-> twist_stamper)
            nav2_nodes = [
                Node(
                    package='nav2_controller',
                    executable='controller_server',
                    name='controller_server',
                    output='screen',
                    parameters=[nav2_configured_params],
                    remappings=[('cmd_vel', 'cmd_vel_nav')],
                ),
                Node(package='nav2_smoother', executable='smoother_server', name='smoother_server', output='screen', parameters=[nav2_configured_params]),
                planner_server_node,
                Node(
                    package='nav2_behaviors',
                    executable='behavior_server',
                    name='behavior_server',
                    output='screen',
                    parameters=[nav2_configured_params],
                    remappings=[('cmd_vel', 'cmd_vel_smoothed')],
                ),
                Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', output='screen', parameters=[nav2_configured_params]),
                Node(package='nav2_waypoint_follower', executable='waypoint_follower', name='waypoint_follower', output='screen', parameters=[nav2_configured_params]),
                Node(
                    package='nav2_velocity_smoother',
                    executable='velocity_smoother',
                    name='velocity_smoother',
                    output='screen',
                    parameters=[nav2_configured_params],
                    remappings=[('cmd_vel', 'cmd_vel_nav'), ('smoothed_cmd_vel', 'cmd_vel_smoothed')],
                ),
                Node(
                    package='nav2_collision_monitor',
                    executable='collision_monitor',
                    name='collision_monitor',
                    output='screen',
                    parameters=[nav2_configured_params, {'cmd_vel_out_topic': 'cmd_vel_sink' if is_train_mode else 'cmd_vel_monitored'}],
                ),
                Node(package='nav2_collision_monitor', executable='collision_detector', name='collision_detector', output='screen', parameters=[nav2_configured_params]),
            ]

        if slam:
            lifecycle_nodes = ['slam_toolbox', *lifecycle_nodes]

        bringup_cmd_group = GroupAction(
            [
                *(SetRemap(src=r[0], dst=r[1]) for r in remappings),
                *nav2_nodes,
                Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation', output='screen', parameters=[{'autostart': True}, {'node_names': lifecycle_nodes}, nav2_configured_params]),
            ]
        )
        result: list = [bringup_cmd_group]
        if slam:
            result.append(
                Node(
                    package='slam_toolbox',
                    executable='async_slam_toolbox_node',
                    name='slam_toolbox',
                    output='screen',
                    parameters=[slam_params],
                    remappings=[(f'/{topic}', PathJoinSubstitution([namespace.substitution, topic])) for topic in ('map', 'map_metadata')],
                )
            )

        controller_launch = nav2_cfg('controllers', local_planner.substitution, 'controller.launch.py').perform(context)
        if os.path.isfile(controller_launch):
            result.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(controller_launch),
                    launch_arguments={
                        'namespace': namespace.substitution,
                        'env_namespace': env_namespace.substitution,
                        'frame': frame.substitution,
                        'base_frame': base_frame.substitution,
                        'use_sim_time': use_sim_time.substitution,
                        'agent': agent.substitution,
                    }.items(),
                )
            )

        return result

    return LaunchDescription([*ld_items, OpaqueFunction(function=launch_setup)])
