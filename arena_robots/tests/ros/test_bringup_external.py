"""Tests for arena_robots.bringup.mobile.external - ExternalBringup."""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path

import pytest


@pytest.fixture
def make_robot(temp_robot_dir: Callable[..., Path]) -> Callable[..., object]:
    from arena_robots.Robot import RobotView

    def factory(external_cfg: dict, name: str = "ext_robot") -> object:
        return RobotView(temp_robot_dir(model_params={"base_frame": "base_link"}, mobile_cap={"external": external_cfg}, name=name))

    return factory


class TestExternalBringupAttributes:
    def test_kind_value(self):
        from arena_robots.bringup.mobile.external import ExternalBringup

        assert ExternalBringup.kind == "external"


class TestExternalBringupCfg:
    def test_cfg_returns_external_sub_block(self, make_robot):
        from arena_robots.bringup.mobile.external import ExternalBringup

        robot = make_robot({"launch_file": "/path/to/launch.py"})
        b = ExternalBringup(robot=robot, namespace="/ns")
        assert b._cfg == {"launch_file": "/path/to/launch.py"}

    def test_launch_file_present(self, make_robot):
        from arena_robots.bringup.mobile.external import ExternalBringup

        robot = make_robot({"launch_file": "/my/launch.py"})
        b = ExternalBringup(robot=robot, namespace="/ns")
        assert b.launch_file == "/my/launch.py"

    def test_launch_file_missing_is_empty(self, make_robot):
        from arena_robots.bringup.mobile.external import ExternalBringup

        robot = make_robot({})
        b = ExternalBringup(robot=robot, namespace="/ns")
        assert b.launch_file == ""

    def test_launch_actions_without_launch_file_starts_nothing(self, make_robot):
        from launch.actions import IncludeLaunchDescription, LogInfo

        from arena_robots.bringup.mobile.external import ExternalBringup

        robot = make_robot({})
        b = ExternalBringup(robot=robot, namespace="/ns")
        actions = b._launch_actions()
        assert not any(isinstance(a, IncludeLaunchDescription) for a in actions)
        assert all(isinstance(a, LogInfo) for a in actions)

    def test_launch_file_kwarg_satisfies_requirement(self, make_robot):
        from arena_robots.bringup.mobile.external import ExternalBringup

        robot = make_robot({})
        b = ExternalBringup(robot=robot, namespace="/ns")
        assert len(b._launch_actions(launch_file="/from/cli.py")) == 1

    def test_requires_from_cfg(self, make_robot):
        from arena_robots.bringup.mobile.external import ExternalBringup

        robot = make_robot({"launch_file": "x.py", "requires": ["mobile", "arm"]})
        b = ExternalBringup(robot=robot, namespace="/ns")
        assert b.requires == frozenset({"mobile", "arm"})

    def test_extra_dict_returned(self, make_robot):
        from arena_robots.bringup.mobile.external import ExternalBringup

        robot = make_robot({"launch_file": "x.py", "extra": {"speed": 1.5}})
        b = ExternalBringup(robot=robot, namespace="/ns")
        assert b.extra == {"speed": 1.5}


class TestExternalBringupTopics:
    def test_goal_topic_contains_namespace(self, make_robot):
        from arena_robots.bringup.mobile.external import ExternalBringup

        robot = make_robot({"launch_file": "x.py"})
        b = ExternalBringup(robot=robot, namespace="/myns")
        assert "goal_pose" in b.goal_topic
        assert "myns" in b.goal_topic

    def test_cmd_vel_topic_contains_namespace(self, make_robot):
        from arena_robots.bringup.mobile.external import ExternalBringup

        robot = make_robot({"launch_file": "x.py"})
        b = ExternalBringup(robot=robot, namespace="/myns")
        assert "cmd_vel" in b.cmd_vel_topic
        assert "myns" in b.cmd_vel_topic


class TestExternalBringupLaunchActions:
    @pytest.fixture
    def make_bringup(self, make_robot: Callable[..., object]) -> Callable[..., object]:
        from arena_robots.bringup.mobile.external import ExternalBringup

        def factory(extra_cfg: dict | None = None) -> object:
            cfg = {"launch_file": "/launch/ext.py"}
            if extra_cfg:
                cfg.update(extra_cfg)
            return ExternalBringup(robot=make_robot(cfg), namespace="/ns")

        return factory

    def test_returns_list(self, make_bringup):
        b = make_bringup()
        actions = b._launch_actions()
        assert isinstance(actions, list)
        assert len(actions) == 1

    def test_use_sim_time_false(self, make_bringup):
        b = make_bringup()
        actions = b._launch_actions(use_sim_time=False)
        args = dict(actions[0].launch_arguments)
        assert args["use_sim_time"] == "false"

    def test_use_sim_time_true(self, make_bringup):
        b = make_bringup()
        actions = b._launch_actions(use_sim_time=True)
        args = dict(actions[0].launch_arguments)
        assert args["use_sim_time"] == "true"

    def test_extra_args_included_as_strings(self, make_bringup):
        b = make_bringup(extra_cfg={"extra": {"speed": 2}})
        actions = b._launch_actions()
        args = dict(actions[0].launch_arguments)
        assert args.get("speed") == "2"

    def test_namespace_in_args(self, make_bringup):
        b = make_bringup()
        actions = b._launch_actions()
        args = dict(actions[0].launch_arguments)
        assert "ns" in args["namespace"]

    def test_extra_kwargs_ignored(self, make_bringup):
        b = make_bringup()
        actions = b._launch_actions(unknown="ignored")
        assert isinstance(actions, list)
