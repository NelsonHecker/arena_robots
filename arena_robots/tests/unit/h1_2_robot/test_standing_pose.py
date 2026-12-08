"""Contract test CT-03: H1-2 standing pose matches the deploy config's default angles."""

from __future__ import annotations

import xml.etree.ElementTree as ET

import pytest
from arena_robots.Robot import RobotIdentifier

DEFAULT_LEG_ANGLES = {
    "left_hip_yaw_joint": 0.0,
    "left_hip_pitch_joint": -0.16,
    "left_hip_roll_joint": 0.0,
    "left_knee_joint": 0.36,
    "left_ankle_pitch_joint": -0.2,
    "left_ankle_roll_joint": 0.0,
    "right_hip_yaw_joint": 0.0,
    "right_hip_pitch_joint": -0.16,
    "right_hip_roll_joint": 0.0,
    "right_knee_joint": 0.36,
    "right_ankle_pitch_joint": -0.2,
    "right_ankle_roll_joint": 0.0,
}


def test_h1_2_standing_pose_matches_policy_defaults() -> None:
    pytest.importorskip("xacro", reason="xacro CLI required to render URDF")
    view = RobotIdentifier("h1_2").resolve_sync()
    root = ET.fromstring(view.caps.rendered_urdf())
    seen = 0
    for ctrl in root.findall("ros2_control"):
        for joint in ctrl.findall("joint"):
            name = joint.get("name", "")
            state_if = joint.find("state_interface[@name='position']")
            assert state_if is not None
            init = state_if.find("param[@name='initial_value']")
            assert init is not None
            expected = DEFAULT_LEG_ANGLES.get(name, 0.0)
            assert float(init.text or "") == pytest.approx(expected, abs=1e-9)
            seen += 1
    assert seen == 27
