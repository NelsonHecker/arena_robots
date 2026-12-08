"""Contract test CT-04: H1 drive train terms and URDF effort limits."""

from __future__ import annotations

import xml.etree.ElementTree as ET

import pytest
import yaml
from arena_robots import served_urdf
from arena_robots.Robot import RobotIdentifier

EXPECTED_EFFORT = {
    "left_hip_yaw_joint": 200.0,
    "left_hip_roll_joint": 200.0,
    "left_hip_pitch_joint": 200.0,
    "left_knee_joint": 300.0,
    "left_ankle_joint": 40.0,
    "right_hip_yaw_joint": 200.0,
    "right_hip_roll_joint": 200.0,
    "right_hip_pitch_joint": 200.0,
    "right_knee_joint": 300.0,
    "right_ankle_joint": 40.0,
}


def test_h1_drive_train_terms_and_urdf_effort_limits() -> None:
    pytest.importorskip("xacro", reason="xacro CLI required to render URDF")
    view = RobotIdentifier("h1").resolve_sync()
    patches = yaml.safe_load((view.caps.robot_dir / "urdf_patches.yaml").read_text())["patches"]
    assert all("source" in p and p["source"] for p in patches)

    root = ET.fromstring(served_urdf.serve(view, {}, drives=view.effective_caps({}).drives.all()).description)
    ros2_params = {j.get("name", ""): {p.get("name", ""): float(p.text or "") for p in j.findall("param")} for ctrl in root.findall("ros2_control") for j in ctrl.findall("joint")}
    urdf_limits = {j.get("name", ""): float(j.find("limit").get("effort", "0")) for j in root.findall("joint") if j.find("limit") is not None}
    for joint_name, effort in EXPECTED_EFFORT.items():
        assert ros2_params[joint_name]["armature"] == pytest.approx(0.01)
        assert ros2_params[joint_name]["frictionloss"] == pytest.approx(0.1)
        assert ros2_params[joint_name]["effort"] == pytest.approx(effort)
        assert urdf_limits[joint_name] == pytest.approx(effort)
