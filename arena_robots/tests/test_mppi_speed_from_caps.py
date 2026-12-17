from __future__ import annotations

from pathlib import Path

import launch
import pytest
import yaml
from arena_rclpy_mixins.yaml_replace import YAMLReplacer
from arena_robots.nav2 import Nav2KinematicsDerivedYAML

NAV2 = Path(__file__).resolve().parents[2] / "arena_robots" / "config" / "nav2"
SHIPPED = yaml.safe_load((NAV2 / "nav2.yaml").read_text())
PERIOD = 1.0 / SHIPPED["controller_server"]["ros__parameters"]["controller_frequency"]


def _mppi(tmp_path: Path, linear: list[float], lateral: list[float] | None = None, costmap_width: float | None = None) -> dict:
    limits = {"linear": linear, "angular": [-2.0, 2.0]} | ({} if lateral is None else {"lateral": lateral})
    mobile = tmp_path / "mobile.yaml"
    mobile.write_text(yaml.safe_dump({"velocity_limits": limits}))
    nav2 = yaml.safe_load((NAV2 / "nav2.yaml").read_text())
    if costmap_width is not None:
        nav2["local_costmap"]["local_costmap"]["ros__parameters"]["width"] = costmap_width
    params = tmp_path / "nav2.yaml"
    params.write_text(yaml.safe_dump(nav2))
    derived = Nav2KinematicsDerivedYAML(str(mobile), str(params)).perform(launch.LaunchContext())
    preset = yaml.safe_load((NAV2 / "controllers" / "mppi" / "controller_config.yaml").read_text())
    return YAMLReplacer(yaml.safe_load(Path(derived).read_text())).replace(preset)["controller_plugins_dict"]["FollowPath"]


@pytest.mark.parametrize("speed", [0.31, 0.5, 1.0, 1.3, 2.0, 2.5])
def test_the_path_holds_the_top_speed_over_the_whole_horizon_inside_the_costmap(speed: float, tmp_path: Path) -> None:
    mppi = _mppi(tmp_path, [-speed, speed])
    covered = speed * mppi["time_steps"] * mppi["model_dt"]
    assert mppi["model_dt"] == pytest.approx(PERIOD)
    assert mppi["prune_distance"] >= covered - 1e-9
    assert covered < SHIPPED["local_costmap"]["local_costmap"]["ros__parameters"]["width"] / 2.0


@pytest.mark.parametrize("speed", [0.31, 0.5, 1.0, 1.3, 2.0, 2.5])
def test_the_control_cost_does_not_outweigh_the_path_pull_below_top_speed(speed: float, tmp_path: Path) -> None:
    mppi = _mppi(tmp_path, [-speed, speed])
    balance = mppi["PathFollowCritic"]["cost_weight"] * mppi["model_dt"] * mppi["vx_std"] ** 2 / mppi["gamma"]
    assert balance > 1.3 * speed


def test_a_slow_base_keeps_the_full_horizon_and_the_preset_sampling(tmp_path: Path) -> None:
    mppi = _mppi(tmp_path, [-0.2, 0.2])
    assert (mppi["time_steps"], mppi["prune_distance"], mppi["vx_std"]) == (56, 1.7, 0.2)


def test_a_smaller_costmap_shortens_the_horizon(tmp_path: Path) -> None:
    mppi = _mppi(tmp_path, [-1.0, 1.0], costmap_width=6.0)
    assert mppi["time_steps"] == 25
    assert mppi["prune_distance"] == pytest.approx(2.5)


def test_the_faster_lateral_axis_sets_the_horizon(tmp_path: Path) -> None:
    assert _mppi(tmp_path, [-0.5, 0.5], lateral=[-2.0, 2.0])["time_steps"] == _mppi(tmp_path, [-2.0, 2.0])["time_steps"]
