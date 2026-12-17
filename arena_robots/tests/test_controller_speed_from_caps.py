from __future__ import annotations

from pathlib import Path

import launch
import pytest
import yaml
from arena_rclpy_mixins.yaml_replace import YAMLReplacer
from arena_robots import ARENA_ROBOTS_DIR
from arena_robots.nav2 import Nav2KinematicsDerivedYAML
from arena_robots.Robot import RobotIdentifier

NAV2 = Path(__file__).resolve().parents[2] / "arena_robots" / "config" / "nav2"
MODELS = sorted(p.parent.name for p in (Path(ARENA_ROBOTS_DIR) / "robots").glob("*/caps.yaml"))
TOP_SPEED = {
    "dwb": ("max_vel_x", "max_speed_xy"),
    "graceful": ("v_linear_max",),
    "hateb": ("robot.max_vel_x",),
    "mppi": ("vx_max",),
    "regulated_pure_pursuit": ("desired_linear_vel",),
    "rotation_shim": ("desired_linear_vel",),
}


def _follow_path(tmp_path: Path, controller: str, mobile: dict) -> dict:
    path = tmp_path / "mobile.yaml"
    path.write_text(yaml.safe_dump(mobile))
    derived = Nav2KinematicsDerivedYAML(str(path), str(NAV2 / "nav2.yaml")).perform(launch.LaunchContext())
    variables = {"namespace": "/env_0/robot", "footprint": "[]", **yaml.safe_load(Path(derived).read_text())}
    preset = yaml.safe_load((NAV2 / "controllers" / controller / "controller_config.yaml").read_text())
    return YAMLReplacer(variables).replace(preset)["controller_plugins_dict"]["FollowPath"]


def _value(plugin: dict, dotted: str) -> float:
    for key in dotted.split("."):
        plugin = plugin[key]
    return plugin


@pytest.mark.parametrize("controller", sorted(TOP_SPEED))
@pytest.mark.parametrize("speed", [0.31, 1.7])
def test_every_classical_controller_plans_at_the_top_speed_of_the_caps(controller: str, speed: float, tmp_path: Path) -> None:
    plugin = _follow_path(tmp_path, controller, {"velocity_limits": {"linear": [-speed, speed], "angular": [-2.0, 2.0]}})
    assert [_value(plugin, key) for key in TOP_SPEED[controller]] == [speed] * len(TOP_SPEED[controller])


@pytest.mark.parametrize("speed", [0.31, 1.7, 2.5])
def test_the_dwb_path_covers_a_rollout_at_the_top_speed(speed: float, tmp_path: Path) -> None:
    plugin = _follow_path(tmp_path, "dwb", {"velocity_limits": {"linear": [-speed, speed], "angular": [-2.0, 2.0]}})
    assert plugin["forward_prune_distance"] >= speed * plugin["sim_time"] + plugin["GoalAlign.forward_point_distance"]


def test_a_slow_base_keeps_the_dwb_path_of_the_preset(tmp_path: Path) -> None:
    plugin = _follow_path(tmp_path, "dwb", {"velocity_limits": {"linear": [-0.31, 0.31], "angular": [-2.0, 2.0]}})
    assert plugin["forward_prune_distance"] == 2.0


@pytest.mark.parametrize(("speed", "distance"), [(0.31, 0.5), (2.0, 2.0)])
def test_the_shim_heading_point_moves_out_with_the_top_speed(speed: float, distance: float, tmp_path: Path) -> None:
    plugin = _follow_path(tmp_path, "rotation_shim", {"velocity_limits": {"linear": [-speed, speed], "angular": [-2.0, 2.0]}})
    assert plugin["forward_sampling_distance"] == distance


@pytest.mark.parametrize("controller", ["regulated_pure_pursuit", "rotation_shim"])
@pytest.mark.parametrize(("speed", "lookahead", "radius"), [(0.31, 0.6, 0.9), (0.5, 0.6, 0.9), (2.0, 2.4, 3.6)])
def test_pursuit_looks_further_ahead_and_eases_into_curves_with_the_top_speed(controller: str, speed: float, lookahead: float, radius: float, tmp_path: Path) -> None:
    plugin = _follow_path(tmp_path, controller, {"velocity_limits": {"linear": [-speed, speed], "angular": [-2.0, 2.0]}})
    assert plugin["use_velocity_scaled_lookahead_dist"] is True
    assert plugin["min_lookahead_dist"] == 0.6
    assert plugin["max_lookahead_dist"] == pytest.approx(lookahead)
    assert plugin["lookahead_time"] * speed <= plugin["max_lookahead_dist"]
    assert plugin["regulated_linear_scaling_min_radius"] == pytest.approx(radius)


def test_graceful_slows_down_only_below_the_distance_of_its_target(tmp_path: Path) -> None:
    plugin = _follow_path(tmp_path, "graceful", {"velocity_limits": {"linear": [-1.0, 1.0], "angular": [-2.0, 2.0]}})
    assert plugin["slowdown_radius"] < plugin["max_lookahead"]


def test_a_mobile_cap_without_any_speed_still_renders(tmp_path: Path) -> None:
    assert _follow_path(tmp_path, "dwb", {"radius": 0.3})["max_vel_x"] == 0.5


@pytest.mark.parametrize("model", MODELS)
def test_every_shipped_base_names_its_planner_limits(model: str) -> None:
    caps = RobotIdentifier(model).resolve_sync().caps
    if "mobile" in caps.available:
        assert caps.mobile.velocity_limits is not None
