"""Contract test CT-08: G1 README provenance and ground-truth odometry."""

from __future__ import annotations

from arena_robots.Robot import RobotIdentifier


def test_g1_readme_has_provenance_and_odometry_statement() -> None:
    readme = (RobotIdentifier("g1").resolve_sync().caps.robot_dir / "README.md").read_text()
    for required in (
        "g1_29dof_rev_1_0.urdf",
        "de7f712",
        "motion.pt",
        "276801e",
        "BSD-3-Clause",
        "ground truth",
    ):
        assert required in readme
