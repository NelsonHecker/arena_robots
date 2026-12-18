from __future__ import annotations

import inspect
import os
import typing
from collections.abc import Iterable
from typing import ClassVar

from ament_index_python.packages import get_package_share_directory
from launch import Action
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from arena_robots.bringup import Bringup, BringupMeta
from arena_robots.bringup.mobile.rosnav_rl import agent_range_actions
from arena_robots.helpers import Helper
from arena_robots.Sensor import SensorSpec, SensorType
from arena_robots.task_kinds import TaskKind

DEFAULT_INTER_PLANNER = "default"
NO_SPIN_INTER_PLANNER = "default_no_spin"  # the default tree of a base that cannot turn in place


def _load_goto_pose_nav2() -> type:
    from arena_robots.task_server_handlers.goto_pose.nav2 import GotoPoseHandlerNav2

    return GotoPoseHandlerNav2


def scan_topic(sensors: list[SensorSpec], namespace: str) -> str:
    """The first laserscan topic among the sensors, its namespace placeholder resolved, '' without one."""
    for sensor in sensors:
        if str(sensor.type) == SensorType.LASERSCAN.value:
            return sensor.topic.replace("${namespace}", namespace)
    return ""


@BringupMeta.attach(requires={"mobile"}, cap="mobile")
class Nav2Bringup(Bringup):
    kind = "nav2"
    task_handlers: ClassVar[dict] = {TaskKind.GOTO_POSE: _load_goto_pose_nav2}
    renamed: ClassVar[dict[str, str]] = {"local_planner": "controller", "global_planner": "planner"}

    @classmethod
    def unknown_settings(cls, settings: Iterable[str]) -> list[str]:
        known = inspect.signature(cls._launch_arguments).parameters
        return [key for key in settings if key not in known or known[key].kind is inspect.Parameter.VAR_KEYWORD]

    @property
    def native_action_name(self) -> str:
        return self.namespace("navigate_to_pose")

    @property
    def bt_node_name(self) -> str:
        return self.namespace("bt_navigator")

    def _launch_arguments(
        self,
        *,
        use_sim_time: bool = True,
        frame: str = "",
        planner: str = "navfn",
        controller: str = "regulated_pure_pursuit",
        inter_planner: str = DEFAULT_INTER_PLANNER,
        train_mode: bool = False,
        arena_env_node: str = "",
        env_namespace: str = "",
        sensors: list[SensorSpec] | None = None,
        params_overlay: str = "",
        agent: str = "",
        mapping: str = "static",
        composition: bool | str = True,
        **_: object,
    ) -> dict[str, str]:
        """The arguments of `nav2.launch.py`."""
        agent_name = agent or str(self.caps.mobile.sub("rosnav_rl").get("agent", ""))
        if controller == "rosnav_rl" and not agent_name:
            raise ValueError(f"nav2 bringup for '{self.robot.name}' with controller=rosnav_rl missing required 'agent': set caps.yaml mobile 'rosnav_rl.agent' or pass robot.mobile.agent:=<name>")
        if inter_planner == DEFAULT_INTER_PLANNER and self.caps.mobile.min_turning_radius > 0.0:
            inter_planner = NO_SPIN_INTER_PLANNER
        if params_overlay and "/" not in params_overlay:
            params_overlay = os.path.join(get_package_share_directory("arena_robots"), "config", "nav2", "overlays", f"{params_overlay}.yaml")
        if params_overlay and not os.path.isfile(params_overlay):
            raise FileNotFoundError(f"params_overlay {params_overlay!r} does not exist")
        return {
            "robot": self.robot.name,
            "namespace": self.namespace,
            "use_sim_time": str(use_sim_time).lower(),
            "frame": frame,
            "base_frame": self.caps.body.base_frame,
            "global_planner": planner,
            "local_planner": controller,
            "inter_planner": inter_planner,
            "train_mode": str(train_mode).lower(),
            "arena_env_node": arena_env_node,
            "env_namespace": env_namespace,
            "params_overlay": params_overlay,
            "agent": agent_name,
            "mapping": mapping,
            "composition": str(composition).lower(),
            "scan_topic": scan_topic(sensors or [], str(self.namespace)),
            **self.planner_launch_arguments(),
        }

    def _launch_actions(self, **kwargs: typing.Any) -> list[Action]:
        arguments = self._launch_arguments(**self.canonical(kwargs)[0])
        launch_file = PathJoinSubstitution(
            [
                FindPackageShare("arena_robots"),
                "launch",
                "adapters",
                "mobile",
                "nav2.launch.py",
            ]
        )
        actions: list[Action] = [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(launch_file),
                launch_arguments=arguments.items(),
            )
        ]
        if arguments["local_planner"] == "rosnav_rl":
            actions.extend(agent_range_actions(self.robot.name, self.caps.mobile, arguments["agent"]))
        return actions

    def helpers(self, **kwargs: typing.Any) -> list[Helper]:
        from arena_robots.nav2 import nav2_parameter_file, nav2_substitutions

        arguments = self._launch_arguments(**self.canonical(kwargs)[0])
        substitutions = nav2_substitutions(
            **{
                name: arguments[name]
                for name in (
                    "namespace",
                    "frame",
                    "base_frame",
                    "arena_env_node",
                    "env_namespace",
                    "global_planner",
                    "local_planner",
                    "inter_planner",
                    "mapping",
                    "scan_topic",
                    "mobile_caps",
                    "sensors_json",
                    "params_overlay",
                )
            }
        )
        parameters = nav2_parameter_file(substitutions, namespace=arguments["namespace"], use_sim_time=arguments["use_sim_time"], params_overlay=arguments["params_overlay"])
        relay = Helper("arena_robots.clearance_speed_relay:ClearanceSpeedRelay", "clearance_speed_relay", parameters)
        if arguments["train_mode"] == "true":
            return [relay]
        return [
            relay,
            Helper(
                "twist_stamper.twist_unstamper:TwistUnstamper",
                "twist_unstamper",
                {"use_sim_time": arguments["use_sim_time"] == "true"},
                {"cmd_vel_in": "cmd_vel_monitored", "cmd_vel_out": "cmd_vel"},
            ),
        ]
