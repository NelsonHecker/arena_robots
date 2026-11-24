from __future__ import annotations

import json
from typing import ClassVar

import attrs
from launch import Action

from arena_robots.bringup import Bringup, BringupMeta
from arena_robots.bringup.mobile.scripted import common_driver_parameters, driver_node
from arena_robots.caps import ArmSpec
from arena_robots.task_kinds import TaskKind


def _load_reach_pose_scripted() -> type:
    from arena_robots.task_server_handlers.reach_pose.scripted import ReachPoseHandlerScripted

    return ReachPoseHandlerScripted


def _load_play_gesture_scripted() -> type:
    from arena_robots.task_server_handlers.play_gesture.scripted import PlayGestureHandlerScripted

    return PlayGestureHandlerScripted


@BringupMeta.attach(requires={"arm"}, cap="arm")
class ScriptedArmBringup(Bringup):
    """Starts one arena_script driver per arm instance realizing the active phase's ref.arm as joint trajectories."""

    kind = "scripted"
    task_handlers: ClassVar[dict] = {
        TaskKind.REACH_POSE: _load_reach_pose_scripted,
        TaskKind.PLAY_GESTURE: _load_play_gesture_scripted,
    }

    def arms(self) -> dict[str, ArmSpec]:
        """This robot's resolved arm instances, keyed by mount name."""
        arms = self.caps.arm
        if not arms:
            raise ValueError(f"{self.robot.name}: robot.arm:=scripted needs an arm cap with at least one instance")
        return arms

    def instance_name(self, mount: str) -> str:
        """The driver instance of ``mount``, empty for a sole arm."""
        return "" if len(self.arms()) == 1 else mount

    def driver_parameters(self, mount: str, *, frame: str = "", arena_env_node: str = "", env_namespace: str = "", rate_hz: float = 20.0, use_sim_time: bool = True) -> dict[str, object]:
        """ROS parameters of the arena_script driver node of arm ``mount``."""
        arm = self.arms()[mount]
        return {
            **common_driver_parameters(
                self,
                cap="arm",
                instance=self.instance_name(mount),
                mount=mount,
                mounts=self.arms(),
                command_topic=str(self.namespace(arm.controller, "joint_trajectory")),
                base_frame=frame + self.robot.model_params.base_frame,
                arena_env_node=arena_env_node,
                env_namespace=env_namespace,
                rate_hz=rate_hz,
                use_sim_time=use_sim_time,
            ),
            "joint_states_topic": str(self.namespace("joint_states")),
            "chain": list(arm.chain),
            "named_poses": json.dumps(arm.named_poses),
            "gestures": json.dumps({name: attrs.asdict(spec) for name, spec in arm.gestures.items()}),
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
        return [
            driver_node(
                self,
                cap="arm",
                instance=self.instance_name(mount),
                parameters=self.driver_parameters(mount, frame=frame, arena_env_node=arena_env_node, env_namespace=env_namespace, rate_hz=rate_hz, use_sim_time=use_sim_time),
            )
            for mount in self.arms()
        ]
