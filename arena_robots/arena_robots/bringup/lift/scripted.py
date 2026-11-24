from __future__ import annotations

from launch import Action

from arena_robots.actuators import lift_topic
from arena_robots.bringup import Bringup, BringupMeta
from arena_robots.bringup.mobile.scripted import common_driver_parameters, driver_node


@BringupMeta.attach(requires={"lift"}, cap="lift")
class ScriptedLiftBringup(Bringup):
    """Starts one arena_script driver per lift instance realizing the active phase's ref.lift as height commands."""

    kind = "scripted"

    def instance_name(self, mount: str) -> str:
        """The driver instance of ``mount``, empty for a sole lift."""
        return "" if len(self.caps.lift or {}) == 1 else mount

    def driver_parameters(self, mount: str, *, frame: str = "", arena_env_node: str = "", env_namespace: str = "", rate_hz: float = 20.0, use_sim_time: bool = True) -> dict[str, object]:
        """ROS parameters of the arena_script driver node of lift ``mount``."""
        return common_driver_parameters(
            self,
            cap="lift",
            instance=self.instance_name(mount),
            mount=mount,
            mounts=self.caps.lift or {},
            command_topic=lift_topic(str(self.namespace), mount),
            base_frame=frame + self.robot.model_params.base_frame,
            arena_env_node=arena_env_node,
            env_namespace=env_namespace,
            rate_hz=rate_hz,
            use_sim_time=use_sim_time,
        )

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
                cap="lift",
                instance=self.instance_name(mount),
                parameters=self.driver_parameters(mount, frame=frame, arena_env_node=arena_env_node, env_namespace=env_namespace, rate_hz=rate_hz, use_sim_time=use_sim_time),
            )
            for mount in self.caps.lift or {}
        ]
