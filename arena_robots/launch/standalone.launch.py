"""Standalone robot bringup launch (no task_generator)."""

from arena_rclpy_mixins.launch_argument import LaunchArgument
from arena_robots.bringup import check_caps, task_server, BRINGUPS
from arena_robots.helpers import helper_actions
from arena_robots.request import InstanceRequest
from arena_robots.Robot import RobotIdentifier
from launch import LaunchDescription
from launch.actions import GroupAction, OpaqueFunction
from launch_ros.actions import PushRosNamespace


def generate_launch_description():
    ld_items = []
    LaunchArgument.auto_append(ld_items)

    robot_arg = LaunchArgument('robot', description='Robot model name.')
    namespace_arg = LaunchArgument('namespace', description='ROS namespace of the robot.')
    bringup_arg = LaunchArgument('bringup', default_value='nav2', description='Bringup kind of the robot.')
    cap_arg = LaunchArgument('cap', default_value='mobile', description='Robot capability the bringup is for.')
    use_sim_time_arg = LaunchArgument('use_sim_time', default_value='true', description='Whether nodes follow the simulator clock.')
    frame_arg = LaunchArgument('frame', default_value='', description='Frame prefix of the robot.')

    def _compose(context, *args, **kwargs):
        name = robot_arg.substitution.perform(context)
        ns = '/' + namespace_arg.substitution.perform(context).strip('/')
        kind = bringup_arg.substitution.perform(context)
        cap = cap_arg.substitution.perform(context)
        use_sim_time_str = use_sim_time_arg.substitution.perform(context)
        frame = frame_arg.substitution.perform(context)

        use_sim_time = use_sim_time_str.lower() in ('true', '1', 'yes')

        view = RobotIdentifier(name).resolve_sync()
        bringup = BRINGUPS[cap].get(kind)(robot=view, namespace=ns, request=InstanceRequest())
        check_caps(bringup)

        bringup_actions = bringup._launch_actions(use_sim_time=use_sim_time, frame=frame)
        helpers = [*bringup.telemetry_helpers(), *bringup.helpers(use_sim_time=use_sim_time, frame=frame)]

        return [GroupAction([PushRosNamespace(ns), *bringup_actions, task_server([bringup], frame=frame, use_sim_time=use_sim_time), *helper_actions(helpers, ns)])]

    return LaunchDescription([*ld_items, OpaqueFunction(function=_compose)])
