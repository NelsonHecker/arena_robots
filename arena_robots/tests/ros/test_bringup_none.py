"""Tests for arena_robots.bringup.mobile.none - NoneBringup."""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path

import pytest


@pytest.fixture
def robot(temp_robot_dir: Callable[..., Path]) -> object:
    from arena_robots.Robot import RobotView

    return RobotView(temp_robot_dir(model_params={"base_frame": "base_link"}, mobile_cap={"odom_frame": "odom"}, name="test_robot"))


class TestNoneBringupProperties:
    def test_goal_topic_is_goal_pose_under_the_namespace(self, robot):
        from arena_robots.bringup.mobile.none import NoneBringup

        b = NoneBringup(robot=robot, namespace="/ns1")
        assert "goal_pose" in b.goal_topic
        assert "ns1" in b.goal_topic


class TestNoneBringupLaunchActions:
    def test_launches_one_action_and_ignores_extra_kwargs(self, robot):
        from arena_robots.bringup.mobile.none import NoneBringup

        b = NoneBringup(robot=robot, namespace="/robot1")
        assert len(b._launch_actions(use_sim_time=False, extra_kwarg="ignored")) == 1
