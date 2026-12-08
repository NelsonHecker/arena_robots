"""Contract test CT-05: G1 effective caps, holonomy, limits, footprint and fall limits."""

from __future__ import annotations

import pytest
from arena_robots.Robot import RobotIdentifier

TRAINED_LINEAR_MAX = 1.0
TRAINED_ANGULAR_MAX = 1.0


def test_g1_effective_caps_and_fall_limits() -> None:
    pytest.importorskip("xacro", reason="xacro CLI required to render URDF")
    caps = RobotIdentifier("g1").resolve_sync().effective_caps({})
    mobile = caps.mobile
    assert mobile.is_holonomic is True
    vel = mobile.limits.velocity
    assert (vel["linear"].min, vel["linear"].max) == (-0.5, 0.5)
    assert (vel["lateral"].min, vel["lateral"].max) == (-0.3, 0.3)
    assert (vel["angular"].min, vel["angular"].max) == (-0.5, 0.5)
    assert max(abs(vel["linear"].min), abs(vel["linear"].max)) <= TRAINED_LINEAR_MAX
    assert max(abs(vel["lateral"].min), abs(vel["lateral"].max)) <= TRAINED_LINEAR_MAX
    assert max(abs(vel["angular"].min), abs(vel["angular"].max)) <= TRAINED_ANGULAR_MAX

    xs = [x for x, _ in mobile.footprint]
    ys = [y for _, y in mobile.footprint]
    assert max(xs) - min(xs) == pytest.approx(0.20)
    assert max(ys) - min(ys) == pytest.approx(0.45)
    assert mobile.footprint_padding == pytest.approx(0.05)

    assert mobile.laser is not None
    assert mobile.laser.num_beams == 1080
    assert mobile.laser.range == pytest.approx(40.0)
    assert mobile.laser.update_rate == pytest.approx(10.0)

    assert mobile.fall is not None
    assert mobile.fall.min_height == pytest.approx(0.5)
    assert mobile.fall.max_roll == pytest.approx(0.8)
    assert mobile.fall.max_pitch == pytest.approx(0.8)
    assert caps.warnings() == []
