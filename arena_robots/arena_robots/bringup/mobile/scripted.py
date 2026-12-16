from __future__ import annotations

import math
from collections.abc import Iterable
from typing import ClassVar

from launch import Action
from launch_ros.actions import Node

from arena_robots.bringup import Bringup, BringupMeta
from arena_robots.caps import MobileSpec
from arena_robots.task_kinds import TaskKind


def _load_goto_pose_scripted() -> type:
    from arena_robots.task_server_handlers.goto_pose._passthrough import GotoPoseHandlerScripted

    return GotoPoseHandlerScripted


_RAMP_S = 0.5


def _acceleration(mobile: MobileSpec) -> tuple[float, float]:
    """The base's linear and angular acceleration: the planner limits, else the drive limits, else the rate reaching top speed in 0.5 s."""
    planner = mobile.acceleration_limits
    if planner is not None:
        return float(planner.linear), float(planner.angular)
    drive = {} if mobile.limits is None else mobile.limits.acceleration
    velocity = mobile.velocity_limits
    assert velocity is not None
    out: list[float] = []
    for axis, top in (("linear", velocity.linear.max), ("angular", velocity.angular.max)):
        bound = drive.get(axis, math.inf)
        out.append(float(bound) if math.isfinite(bound) else float(top) / _RAMP_S)
    return out[0], out[1]


def common_driver_parameters(
    bringup: Bringup,
    *,
    cap: str,
    instance: str,
    mount: str,
    mounts: Iterable[str],
    command_topic: str,
    base_frame: str,
    arena_env_node: str,
    env_namespace: str,
    rate_hz: float,
    use_sim_time: bool,
) -> dict[str, object]:
    """Parameters every arena_script driver node takes, whatever its cap."""
    status = bringup.namespace("script", cap, instance, "status") if instance else bringup.namespace("script", cap, "status")
    return {
        "use_sim_time": use_sim_time,
        "cap": cap,
        "instance": instance,
        "mount": mount,
        **({"mounts": names} if (names := list(mounts)) else {}),
        "task_phase_topic": str(bringup.namespace("task_phase")),
        "status_topic": str(status),
        "command_topic": command_topic,
        "task_pose_topic": str(bringup.namespace("task_pose")),
        "peds_topic": f"{env_namespace.rstrip('/')}/arena_peds",
        "env_node": arena_env_node,
        "env_namespace": env_namespace,
        "base_frame": base_frame,
        "world_dir": "",
        "rate_hz": float(rate_hz),
    }


def driver_node(bringup: Bringup, *, cap: str, instance: str, parameters: dict[str, object]) -> Node:
    """The arena_script driver node of one cap instance, after checking the package is installed."""
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

    try:
        get_package_share_directory("arena_script")
    except PackageNotFoundError as exc:
        raise ValueError(f"robot {bringup.robot.name!r}: robot.{cap}:=scripted needs the arena_script package, build it with arena build") from exc
    return Node(
        package="arena_script",
        executable="driver",
        name=f"arena_script_{cap}_{instance}" if instance else f"arena_script_{cap}",
        namespace=str(bringup.namespace),
        parameters=[parameters],
        output="screen",
    )


@BringupMeta.attach(requires={"mobile"}, cap="mobile")
class ScriptedBringup(Bringup):
    """Starts the arena_script driver realizing the active phase's ref.mobile as cmd_vel, and no navigation stack."""

    kind = "scripted"
    task_handlers: ClassVar[dict] = {TaskKind.GOTO_POSE: _load_goto_pose_scripted}

    @property
    def goal_topic(self) -> str:
        return self.namespace("goal_pose")

    @property
    def cmd_vel_topic(self) -> str:
        return self.namespace("cmd_vel")

    def driver_parameters(self, *, frame: str = "", arena_env_node: str = "", env_namespace: str = "", rate_hz: float = 20.0, use_sim_time: bool = True) -> dict[str, object]:
        """ROS parameters of the arena_script driver node for this robot."""
        mobile = self.caps.mobile
        velocity = mobile.velocity_limits
        if velocity is None:
            raise ValueError(f"robot {self.robot.name!r}: robot.mobile:=scripted needs mobile.velocity_limits in caps.yaml")
        a_max, alpha_max = _acceleration(mobile)
        return {
            **common_driver_parameters(
                self,
                cap="mobile",
                instance="",
                mount="",
                mounts=(),
                command_topic=str(self.cmd_vel_topic),
                base_frame=frame + self.robot.model_params.base_frame,
                arena_env_node=arena_env_node,
                env_namespace=env_namespace,
                rate_hz=rate_hz,
                use_sim_time=use_sim_time,
            ),
            "v_max": float(velocity.linear.max),
            "w_max": float(velocity.angular.max),
            "vy_max": float(velocity.lateral.max) if velocity.lateral is not None else 0.0,
            "a_max": a_max,
            "alpha_max": alpha_max,
            "holonomic": mobile.is_holonomic,
        }

    def _launch_actions(
        self,
        *,
        use_sim_time: bool = True,
        frame: str = "",
        arena_env_node: str = "",
        env_namespace: str = "",
        rate_hz: float = 20.0,
        **_: object,
    ) -> list[Action]:
        parameters = self.driver_parameters(frame=frame, arena_env_node=arena_env_node, env_namespace=env_namespace, rate_hz=rate_hz, use_sim_time=use_sim_time)
        return [driver_node(self, cap="mobile", instance="", parameters=parameters)]
