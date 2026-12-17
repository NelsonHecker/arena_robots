from __future__ import annotations

from arena_robots.bringup import Bringup
from arena_robots.bringup.mobile.nav2 import Nav2Bringup


def test_old_nav2_names_reach_the_current_ones() -> None:
    assert Nav2Bringup.canonical({"local_planner": "dwb", "global_planner": "smac_2d", "mapping": "slam"}) == ({"mapping": "slam", "controller": "dwb", "planner": "smac_2d"}, ["local_planner", "global_planner"])


def test_the_current_name_wins_over_the_old_one_in_any_order() -> None:
    assert Nav2Bringup.canonical({"local_planner": "dwb", "controller": "mppi"})[0] == {"controller": "mppi"}
    assert Nav2Bringup.canonical({"controller": "mppi", "local_planner": "dwb"})[0] == {"controller": "mppi"}


def test_nav2_names_the_settings_it_does_not_read() -> None:
    assert Nav2Bringup.unknown_settings(["controller", "planner", "inter_planner", "agent", "train_mode", "mapping", "controler"]) == ["controler"]


def test_a_bringup_without_renames_or_checks_passes_settings_through() -> None:
    assert Bringup.canonical({"local_planner": "x"}) == ({"local_planner": "x"}, [])
    assert Bringup.unknown_settings(["anything"]) == []
