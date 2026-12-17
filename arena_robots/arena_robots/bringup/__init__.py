from __future__ import annotations

import functools
import json
import os
from abc import ABC, abstractmethod
from collections.abc import Callable, Iterable, Mapping, Sequence
from typing import TYPE_CHECKING, ClassVar

import attrs
import yaml

if TYPE_CHECKING:
    from arena_robots.caps import RobotCaps
    from arena_robots.Robot import RobotView
    from arena_robots.Sensor import SensorSpec
    from arena_robots.task_server_handlers import TaskHandler

from arena_rclpy_mixins.shared import Namespace
from launch import Action

from arena_robots import urdf_facts
from arena_robots.helpers import Helper
from arena_robots.request import InstanceRequest
from arena_robots.Sensor import SensorType
from arena_robots.sensor_geometry import parse_sensor_geometry
from arena_robots.served_urdf import content_addressed
from arena_robots.task_kinds import TaskKind


class AdapterCapMismatch(RuntimeError):
    pass


def _to_frozenset_str(v: str | Iterable[str]) -> frozenset[str]:
    if isinstance(v, str):
        return frozenset({v})
    return frozenset(v)


@attrs.frozen
class BringupMeta:
    """Static metadata attached to a Bringup class."""

    requires: frozenset[str] = attrs.field(converter=_to_frozenset_str)
    cap: str = ""

    @classmethod
    def attach[T: type[Bringup]](cls, *, requires: str | Iterable[str], cap: str = "") -> Callable[[T], T]:
        meta = cls(requires=requires, cap=cap)

        def wrap(target: T) -> T:
            target._bringup_meta = meta
            return target

        return wrap


class Bringup(ABC):
    kind: ClassVar[str]
    _bringup_meta: ClassVar[BringupMeta]
    task_handlers: ClassVar[dict[TaskKind, Callable[[], type[TaskHandler]]]] = {}
    renamed: ClassVar[dict[str, str]] = {}

    def __init__(self, robot: RobotView, namespace: str, *, frame: str = "", request: InstanceRequest | None = None) -> None:
        self.robot = robot
        self.namespace = Namespace(namespace)
        self.frame = frame
        self.request = request if request is not None else InstanceRequest()

    @property
    def parts(self) -> dict[str, list]:
        return self.request.parts

    @functools.cached_property
    def caps(self) -> RobotCaps:
        """The instance's effective caps: parts, frame overrides and cap overrides applied."""
        return self.request.caps_of(self.robot)

    @classmethod
    def canonical(cls, settings: Mapping[str, object]) -> tuple[dict[str, object], list[str]]:
        """The settings under their current names, the current name winning, and the deprecated names used."""
        out = {key: value for key, value in settings.items() if key not in cls.renamed}
        used = [key for key in settings if key in cls.renamed]
        for key in used:
            out.setdefault(cls.renamed[key], settings[key])
        return out, used

    @classmethod
    def unknown_settings(cls, settings: Iterable[str]) -> list[str]:
        """The settings this bringup does not read, empty for a bringup that does not check them."""
        return []

    def _temp_yaml(self, stem: str, data: dict) -> str:
        return str(content_addressed(yaml.safe_dump(data).encode(), ".yaml", stem=f"{stem}_"))

    def planner_launch_arguments(self) -> dict[str, str]:
        """`mobile_caps` (content-addressed temp file of the effective mobile cap with the laser block and wheelbase of the rendered URDF) and `sensors_json` (effective sensors with their geometry) for the nav2 launch files."""
        laser = self.caps.laser_block()
        geometry = parse_sensor_geometry(self.caps.rendered_urdf())
        sensors = self.robot.effective_sensors(self.parts, frames=self.caps.frames or None)
        controller = self.robot.drive_controller()
        wheelbase = None if controller is None else urdf_facts.wheelbase(self.caps.rendered_urdf(), controller[1], controller[2])
        return {
            "mobile_caps": self._temp_yaml("mobile_caps", {**self.caps.mobile.raw, **({} if laser is None else {"laser": laser}), **({} if wheelbase is None else {"wheelbase": wheelbase})}),
            "sensors_json": json.dumps(
                [
                    {
                        "name": s.name,
                        "type": s.type.value if isinstance(s.type, SensorType) else str(s.type),
                        "topic": s.topic,
                        "frame": s.frame,
                        "sensor": s.sensor,
                        "geometry": attrs.asdict(geometry[s.sensor]) if s.sensor in geometry else None,
                    }
                    for s in sensors
                ]
            ),
        }

    @property
    def cap(self) -> str:
        return self._bringup_meta.cap

    @abstractmethod
    def _launch_actions(
        self,
        *,
        use_sim_time: bool = True,
        frame: str = "",
        arena_env_node: str = "",
        env_namespace: str = "",
        sensors: list[SensorSpec] | None = None,
    ) -> list[Action]: ...

    def helpers(
        self,
        *,
        use_sim_time: bool = True,
        frame: str = "",
        arena_env_node: str = "",
        env_namespace: str = "",
        sensors: list[SensorSpec] | None = None,
        **_: object,
    ) -> list[Helper]:
        """The small Python nodes this part of the robot needs, given the arguments of `_launch_actions`."""
        return []

    def telemetry_helpers(self, *, acoustics: bool = True) -> list[Helper]:
        """The power and, with acoustics, ego-noise publishers of the robot."""
        from ament_index_python.packages import get_package_share_directory as get_share

        helpers = []

        power_params = self.robot.power_profile(self.caps)
        if power_params is not None:
            helpers.append(Helper("arena_robots.power_publisher:PowerPublisher", "power_publisher", power_params))

        if not acoustics:
            return helpers

        profile = self.caps.acoustics
        profile_path = self._temp_yaml("acoustics_profile", profile.raw) if profile is not None else os.path.join(get_share('arena_robots'), 'config', 'acoustic_profile.yaml')
        if os.path.isfile(profile_path):
            helpers.append(Helper("arena_robots.acoustics_publisher:AcousticsPublisher", "acoustics_publisher", {'robot_name': self.robot.name, 'profile_path': profile_path}))

        return helpers

    @property
    def requires(self) -> frozenset[str]:
        return self._bringup_meta.requires

    @property
    def accepts_task_kinds(self) -> frozenset[TaskKind]:
        return frozenset(self.task_handlers.keys())


def check_caps(bringup: Bringup) -> None:
    available = bringup.caps.available
    missing = bringup.requires - available
    if missing:
        raise AdapterCapMismatch(f"Bringup {bringup.kind!r} requires caps {sorted(missing)} but robot {bringup.robot.name!r} only advertises {sorted(available)}")


def task_server(bringups: Sequence[Bringup], *, frame: str, use_sim_time: bool) -> Action:
    """The launch of the task server for the parts of one robot, in the namespace of the group it is in."""
    from launch_ros.actions import Node

    robot = bringups[0]
    return Node(
        package="arena_robots",
        executable="task_server",
        name="task_server",
        parameters=[
            {
                "robot_name": robot.robot.name,
                "bringup_caps": [b.cap for b in bringups],
                "bringup_kinds": [b.kind for b in bringups],
                "request_json": robot.request.dumps(),
                "frame": frame,
                "use_sim_time": use_sim_time,
            }
        ],
    )


from arena_rclpy_mixins.registry import ClassRegistry

BRINGUPS: dict[str, ClassRegistry[str, type[Bringup]]] = {
    "mobile": ClassRegistry(),
    "arm": ClassRegistry(),
    "lift": ClassRegistry(),
    "gripper": ClassRegistry(),
}

from . import arm, gripper, lift, mobile  # noqa: F401, E402
