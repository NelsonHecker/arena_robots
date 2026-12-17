"""The launch of a robot's helper process."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

NAMESPACE = "/arena/env_0/arena_env_node/jackal"


def _command(helpers: list, log_level: str = "") -> list[str]:
    from arena_bringup.extensions.NodeLogLevelExtension import SetGlobalLogLevelAction
    from arena_robots.helpers import helper_actions
    from launch import LaunchContext
    from launch.utilities import perform_substitutions
    from launch_ros.actions import PushRosNamespace

    context = LaunchContext()
    PushRosNamespace(NAMESPACE).execute(context)
    if log_level:
        SetGlobalLogLevelAction(log_level).execute(context)
    (compose,) = helper_actions(helpers, NAMESPACE)
    (node,) = compose.execute(context)
    node._perform_substitutions(context)
    return [perform_substitutions(context, part) for part in node.cmd if all(type(s).__name__ != "LocalSubstitution" for s in part)]


def _after(command: list[str], flag: str) -> list[str]:
    return [command[i + 1] for i, word in enumerate(command) if word == flag]


def _meshnav_unstamper() -> list:
    from arena_robots.bringup.mobile.meshnav import MeshNavBringup
    from arena_robots.Robot import RobotIdentifier

    return MeshNavBringup(RobotIdentifier("jackal").resolve_sync(), NAMESPACE).helpers(use_sim_time=True)


def test_a_robot_without_helpers_starts_no_process() -> None:
    from arena_robots.helpers import helper_actions

    assert helper_actions([], NAMESPACE) == []


def test_parameters_and_remaps_are_scoped_to_the_name_the_node_runs_under() -> None:
    command = _command(_meshnav_unstamper())
    assert "twist_stamper.twist_unstamper:TwistUnstamper" in command
    remaps = _after(command, "-r")
    assert "twist_unstamper:__node:=meshnav_unstamper" in remaps
    assert "meshnav_unstamper:cmd_vel_in:=move_base_flex/cmd_vel" in remaps
    assert "meshnav_unstamper:cmd_vel_out:=cmd_vel" in remaps
    (params,) = _after(command, "--params-file")
    assert yaml.safe_load(Path(params).read_text()) == {"/**/meshnav_unstamper": {"ros__parameters": {"use_sim_time": True}}}


def test_the_log_level_rules_reach_the_nodes_by_name() -> None:
    levels = _after(_command(_meshnav_unstamper(), "{**/meshnav_unstamper:debug, error}"), "--log-level")
    assert f"{NAMESPACE.strip('/').replace('/', '.')}.meshnav_unstamper:=debug" in levels


def test_a_dead_helper_process_names_the_lost_nodes_and_leaves_the_launch_running(caplog: pytest.LogCaptureFixture) -> None:
    from arena_robots.helpers import Helper, helper_actions
    from launch import LaunchDescription, LaunchService
    from launch.logging import get_logger

    get_logger("robot_helper").addHandler(caplog.handler)
    helpers = [Helper("nosuch_module:Nothing", "nothing"), Helper("nosuch_module:Other", "other")]
    service = LaunchService(noninteractive=True)
    service.include_launch_description(LaunchDescription(helper_actions(helpers, "/gone")))
    assert service.run() == 0
    assert "/gone: the helper process exited with code 1, these nodes are gone until the robot respawns: nothing, other" in caplog.text
