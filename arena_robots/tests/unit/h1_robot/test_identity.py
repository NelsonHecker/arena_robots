"""Contract test CT-01: H1 identity and standing-pose forward kinematics."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml
from arena_robots.Robot import RobotIdentifier

TOLERANCE_M = 0.005


def _rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )


def _axis_angle_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
    norm = float(np.linalg.norm(axis))
    if norm == 0.0 or angle == 0.0:
        return np.eye(3, dtype=float)
    ux, uy, uz = axis / norm
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return np.array(
        [
            [t * ux * ux + c, t * ux * uy - s * uz, t * ux * uz + s * uy],
            [t * ux * uy + s * uz, t * uy * uy + c, t * uy * uz - s * ux],
            [t * ux * uz - s * uy, t * uy * uz + s * ux, t * uz * uz + c],
        ],
        dtype=float,
    )


def _transform(xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> np.ndarray:
    mat = np.eye(4, dtype=float)
    mat[:3, :3] = _rpy_matrix(*rpy)
    mat[:3, 3] = xyz
    return mat


def _parse_vec(text: str | None) -> tuple[float, float, float]:
    parts = [float(v) for v in (text or "0 0 0").split()]
    return (parts[0], parts[1], parts[2])


def _geometry_lowest_z(geometry: ET.Element) -> float:
    """Lowest local z of a collision primitive, as the box's bottom face or the sphere's pole."""
    box = geometry.find("box")
    if box is not None:
        return -float(box.get("size", "0 0 0").split()[2]) / 2.0
    sphere = geometry.find("sphere")
    if sphere is not None:
        return -float(sphere.get("radius", "0"))
    raise AssertionError(f"unexpected ankle collision geometry {geometry!r}")


def test_h1_identity_and_standing_z_offset() -> None:
    pytest.importorskip("xacro", reason="xacro CLI required to render URDF")
    view = RobotIdentifier("h1").resolve_sync()
    params = yaml.safe_load((view.caps.robot_dir / "model_params.yaml").read_text())
    assert params["robot_model"] == "h1"
    assert params["base_frame"] == "pelvis"
    z_offset = float(params["z_offset"])

    root = ET.fromstring(view.caps.rendered_urdf())
    initial_q: dict[str, float] = {}
    for control in root.findall("ros2_control"):
        for joint in control.findall("joint"):
            name = joint.get("name", "")
            for state in joint.findall("state_interface"):
                if state.get("name") == "position":
                    for param in state.findall("param"):
                        if param.get("name") == "initial_value" and param.text:
                            initial_q[name] = float(param.text)

    children_by_link: dict[str, tuple[str, np.ndarray]] = {}
    for joint in root.findall("joint"):
        parent = joint.find("parent").get("link")
        child = joint.find("child").get("link")
        origin = joint.find("origin")
        xyz = _parse_vec(origin.get("xyz") if origin is not None else None)
        rpy = _parse_vec(origin.get("rpy") if origin is not None else None)
        tf = _transform(xyz, rpy)
        if joint.get("type") in {"revolute", "continuous"}:
            axis_el = joint.find("axis")
            axis = np.array(_parse_vec(axis_el.get("xyz") if axis_el is not None else "1 0 0"), dtype=float)
            rot = np.eye(4, dtype=float)
            rot[:3, :3] = _axis_angle_matrix(axis, initial_q.get(joint.get("name", ""), 0.0))
            tf = tf @ rot
        children_by_link[child] = (parent, tf)

    def link_pose(link_name: str) -> np.ndarray:
        pose = np.eye(4, dtype=float)
        cur = link_name
        while cur != "pelvis":
            parent, tf = children_by_link[cur]
            pose = tf @ pose
            cur = parent
        return pose

    min_foot_z = float("inf")
    for foot in ("left_ankle_link", "right_ankle_link"):
        pose = link_pose(foot)
        link_el = next(el for el in root.findall("link") if el.get("name") == foot)
        for col in link_el.findall("collision"):
            origin = col.find("origin")
            xyz = _parse_vec(origin.get("xyz") if origin is not None else None)
            rpy = _parse_vec(origin.get("rpy") if origin is not None else None)
            col_tf = pose @ _transform(xyz, rpy)
            lowest = _geometry_lowest_z(col.find("geometry"))
            world_pt = col_tf @ np.array([0.0, 0.0, lowest, 1.0], dtype=float)
            min_foot_z = min(min_foot_z, float(world_pt[2]))

    assert math.isfinite(min_foot_z)
    assert abs(z_offset + min_foot_z) <= TOLERANCE_M
