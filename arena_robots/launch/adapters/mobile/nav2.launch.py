"""Nav2 adapter launch."""

import os
import typing

from arena_bringup.extensions.NodeLogLevelExtension import component_log_arguments
from arena_rclpy_mixins.launch_argument import LaunchArgument
from arena_bringup.substitutions import YAMLFileSubstitution, YAMLReplaceSubstitution
from arena_robots.nav2 import nav2_cfg, nav2_parameter_file, nav2_substitutions
from launch import LaunchDescription, SomeSubstitutionsType
from launch.actions import GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node, SetRemap
from launch_ros.descriptions import ComposableNode, ParameterFile
from nav2_common.launch import RewrittenYaml


MAPPING_MODES = ('static', 'slam')  # static = the env's map server, slam = built from the lidar while driving

COMPONENTS = {
    'controller_server': 'nav2_controller::ControllerServer',
    'smoother_server': 'nav2_smoother::SmootherServer',
    'planner_server': 'nav2_planner::PlannerServer',
    'behavior_server': 'behavior_server::BehaviorServer',
    'bt_navigator': 'nav2_bt_navigator::BtNavigator',
    'waypoint_follower': 'nav2_waypoint_follower::WaypointFollower',
    'velocity_smoother': 'nav2_velocity_smoother::VelocitySmoother',
    'collision_monitor': 'nav2_collision_monitor::CollisionMonitor',
    'collision_detector': 'nav2_collision_monitor::CollisionDetector',
}
COSTMAPS = {'controller_server': 'local_costmap/local_costmap', 'planner_server': 'global_costmap/global_costmap'}


class Server(typing.NamedTuple):
    package: str
    name: str
    parameters: tuple[dict[str, str], ...] = ()
    remappings: tuple[tuple[str, str], ...] = ()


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
    composition = LaunchArgument('composition', default_value='false', description='Run the nav2 servers of the robot as components of one container process (true or false).')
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

        is_composed = composition.substitution.perform(context).lower() == 'true'

        planner_server = Server('nav2_planner', 'planner_server')

        if is_planner_only:
            lifecycle_nodes = ['planner_server']
            servers = [planner_server]
        else:
            lifecycle_nodes = full_lifecycle_nodes
            # cmd_vel chain: controller -> cmd_vel_nav -> smoother -> cmd_vel_smoothed <- behaviors
            #                cmd_vel_smoothed -> collision_monitor -> cmd_vel_monitored -> twist_unstamper -> cmd_vel (-> twist_stamper)
            servers = [
                Server('nav2_controller', 'controller_server', remappings=(('cmd_vel', 'cmd_vel_nav'),)),
                Server('nav2_smoother', 'smoother_server'),
                planner_server,
                Server('nav2_behaviors', 'behavior_server', remappings=(('cmd_vel', 'cmd_vel_smoothed'),)),
                Server('nav2_bt_navigator', 'bt_navigator'),
                Server('nav2_waypoint_follower', 'waypoint_follower'),
                Server('nav2_velocity_smoother', 'velocity_smoother', remappings=(('cmd_vel', 'cmd_vel_nav'), ('smoothed_cmd_vel', 'cmd_vel_smoothed'))),
                Server('nav2_collision_monitor', 'collision_monitor', parameters=({'cmd_vel_out_topic': 'cmd_vel_sink' if is_train_mode else 'cmd_vel_monitored'},)),
                Server('nav2_collision_monitor', 'collision_detector'),
            ]

        if slam:
            lifecycle_nodes = ['slam_toolbox', *lifecycle_nodes]

        manager_parameters = [{'autostart': True}, {'node_names': lifecycle_nodes}, nav2_configured_params]
        if is_composed:
            names = [*(name for name in full_lifecycle_nodes if name in lifecycle_nodes), 'lifecycle_manager_navigation']
            nav2_nodes = [
                ComposableNodeContainer(
                    name='nav2_container',
                    namespace='',
                    package='arena_robots',
                    executable='nav2_container',
                    output='screen',
                    parameters=[nav2_configured_params],
                    ros_arguments=component_log_arguments(context, {name: [COSTMAPS[name]] if name in COSTMAPS else [] for name in names}),
                    composable_node_descriptions=[
                        *(ComposableNode(package=s.package, plugin=COMPONENTS[s.name], name=s.name, parameters=[nav2_configured_params, *s.parameters], remappings=s.remappings) for s in servers),
                        ComposableNode(package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager', name='lifecycle_manager_navigation', parameters=manager_parameters),
                    ],
                )
            ]
        else:
            nav2_nodes = [
                *(Node(package=s.package, executable=s.name, name=s.name, output='screen', parameters=[nav2_configured_params, *s.parameters], remappings=s.remappings) for s in servers),
                Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation', output='screen', parameters=manager_parameters),
            ]

        bringup_cmd_group = GroupAction(
            [
                *(SetRemap(src=r[0], dst=r[1]) for r in remappings),
                *nav2_nodes,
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
