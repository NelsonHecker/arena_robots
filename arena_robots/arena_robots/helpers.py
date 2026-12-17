"""The helper process of a robot: its small Python nodes in one process."""

from __future__ import annotations

import typing
from collections.abc import Mapping, Sequence

import attrs
import launch
import launch.logging
import yaml
from launch.actions import OpaqueFunction
from launch.events.process import ProcessExited

from arena_robots.served_urdf import content_addressed

if typing.TYPE_CHECKING:
    from launch_ros.descriptions import ParameterFile


@attrs.frozen
class Helper:
    """A node of the helper process, its parameters a mapping or a params file that names the node."""

    target: str  # <module>:<Class>
    node: str  # the name the class gives itself
    parameters: Mapping[str, typing.Any] | ParameterFile = attrs.field(factory=dict)
    remappings: Mapping[str, str] = attrs.field(factory=dict)
    rename: str = ""  # empty = keep the name of the class

    @property
    def name(self) -> str:
        return self.rename or self.node

    def parameter_file(self) -> str | ParameterFile:
        if not isinstance(self.parameters, Mapping):
            return self.parameters
        document = {f"/**/{self.name}": {"ros__parameters": dict(self.parameters)}}
        return str(content_addressed(yaml.safe_dump(document).encode(), ".yaml", stem=f"{self.name}_"))

    def remap_rules(self) -> list[tuple[str, str]]:
        renamed = [(f"{self.node}:__node", self.rename)] if self.rename else []
        return [*renamed, *((f"{self.name}:{source}", target) for source, target in self.remappings.items())]


def helper_actions(helpers: Sequence[Helper], namespace: str) -> list[launch.Action]:
    """The launch of the one process that runs the helpers in the robot's namespace, nothing without helpers."""
    if not helpers:
        return []
    names = ", ".join(helper.name for helper in helpers)

    def report_exit(event: ProcessExited, context: launch.LaunchContext) -> None:
        if not context.is_shutdown:
            launch.logging.get_logger("robot_helper").error(f"{namespace}: the helper process exited with code {event.returncode}, these nodes are gone until the robot respawns: {names}")

    def compose(context: launch.LaunchContext) -> list[launch.Action]:
        from arena_bringup.extensions.NodeLogLevelExtension import component_log_arguments
        from launch_ros.actions import Node

        return [
            Node(
                package="arena_robots",
                executable="robot_helper",
                namespace=namespace,
                output="screen",
                arguments=[helper.target for helper in helpers],
                parameters=[helper.parameter_file() for helper in helpers if helper.parameters],
                remappings=[rule for helper in helpers for rule in helper.remap_rules()],
                ros_arguments=component_log_arguments(context, {helper.name: [] for helper in helpers}),
                on_exit=report_exit,
            )
        ]

    return [OpaqueFunction(function=compose)]
