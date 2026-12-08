"""Contract test CT-02: H1-2 ros2_control claims only the torso and arms."""

from __future__ import annotations

import xml.etree.ElementTree as ET

import pytest
import yaml
from arena_robots.Robot import RobotIdentifier

LEG_JOINTS = (
    "left_hip_yaw_joint",
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_hip_yaw_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
)


def test_no_controller_claims_leg_joints_and_upper_body_holds_zero() -> None:
    pytest.importorskip("xacro", reason="xacro CLI required to render URDF")
    view = RobotIdentifier("h1_2").resolve_sync()
    control = yaml.safe_load((view.caps.robot_dir / "control.yaml").read_text())
    claimed = set(control["upper_body_controller"]["ros__parameters"]["joints"])
    assert not (claimed & set(LEG_JOINTS))
    assert len(claimed) == 15

    root = ET.fromstring(view.caps.rendered_urdf())
    joints = {j.get("name", ""): j for ctrl in root.findall("ros2_control") for j in ctrl.findall("joint")}
    for leg in LEG_JOINTS:
        cmd_if = joints[leg].find("command_interface[@name='position']")
        assert cmd_if is not None
        assert cmd_if.find("param[@name='initial_value']") is None
    for upper in claimed:
        state_if = joints[upper].find("state_interface[@name='position']")
        assert state_if is not None
        init = state_if.find("param[@name='initial_value']")
        assert init is not None and float(init.text or "") == 0.0
