"""Contract test CT-08: H1-2 README provenance and ground-truth odometry."""

from __future__ import annotations

from arena_robots.Robot import RobotIdentifier


def test_h1_2_readme_has_provenance_and_odometry_statement() -> None:
    readme = (RobotIdentifier("h1_2").resolve_sync().caps.robot_dir / "README.md").read_text()
    for required in (
        "h1_2_handless.urdf",
        "de7f712",
        "motion.pt",
        "276801e",
        "BSD-3-Clause",
        "ground truth",
        "no exported ONNX",
    ):
        assert required in readme
