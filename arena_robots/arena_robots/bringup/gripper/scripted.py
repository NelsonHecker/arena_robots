from __future__ import annotations

from launch import Action

from arena_robots.actuators import gripper_topic
from arena_robots.bringup import Bringup, BringupMeta
from arena_robots.bringup.mobile.scripted import common_driver_parameters, driver_node


@BringupMeta.attach(requires={"gripper"}, cap="gripper")
class ScriptedGripperBringup(Bringup):
    """Starts one arena_script driver per gripper instance realizing the active phase's ref.gripper as GripperCommand messages."""

    kind = "scripted"

    def instance_name(self, mount: str) -> str:
        """The driver instance of ``mount``, empty for a sole gripper."""
        return "" if len(self.caps.gripper or {}) == 1 else mount

    def driver_parameters(self, mount: str, *, frame: str = "", arena_env_node: str = "", env_namespace: str = "", rate_hz: float = 20.0, use_sim_time: bool = True) -> dict[str, object]:
        """ROS parameters of the arena_script driver node of gripper ``mount``."""
        spec = (self.caps.gripper or {})[mount]
        positions = spec.positions
        return {
            **common_driver_parameters(
                self,
                cap="gripper",
                instance=self.instance_name(mount),
                mount=mount,
                mounts=self.caps.gripper or {},
                command_topic=gripper_topic(str(self.namespace), mount),
                base_frame=frame + self.robot.model_params.base_frame,
                arena_env_node=arena_env_node,
                env_namespace=env_namespace,
                rate_hz=rate_hz,
                use_sim_time=use_sim_time,
            ),
            "open_position": float(positions["open"]),
            "close_position": float(positions["close"]),
            "max_effort": float(spec.max_effort),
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
                cap="gripper",
                instance=self.instance_name(mount),
                parameters=self.driver_parameters(mount, frame=frame, arena_env_node=arena_env_node, env_namespace=env_namespace, rate_hz=rate_hz, use_sim_time=use_sim_time),
            )
            for mount in self.caps.gripper or {}
        ]
