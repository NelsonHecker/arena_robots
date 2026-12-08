"""Contract test: a robot's policy joints are declared to Gazebo with their drives, a robot without a policy declares none."""

from __future__ import annotations

import xml.etree.ElementTree as ET

import pytest
from arena_robots import served_urdf
from arena_robots.request import InstanceRequest
from arena_robots.Robot import RobotIdentifier
from arena_robots.SetupFile import Config
from arena_runtime.env.robot_manager.robots_manager import desugar_robot_entry

NAMESPACE = "/arena/env_0/arena_env_node/g1"
GZ_ROS2_CONTROL_PLUGIN = "gz_ros2_control::GazeboSimROS2ControlPlugin"


def _request(entry: str) -> tuple[object, InstanceRequest]:
    view = RobotIdentifier(entry.partition("[")[0]).resolve_sync()
    (cfg,) = Config.parse(desugar_robot_entry(entry))
    return view, InstanceRequest.of(view, cfg)


def _served(entry: str, xacro_args: dict[str, object]) -> ET.Element:
    view, request = _request(entry)
    drives = request.caps_of(view).drives
    served = served_urdf.serve(
        view,
        request.parts,
        request.frames,
        xacro_args=xacro_args,
        drives=drives.all() if drives is not None else {},
        policy=request.policy,
    )
    return ET.fromstring(served.description)


def _plugin(root: ET.Element, name: str) -> ET.Element | None:
    return next((p for p in root.findall("gazebo/plugin") if p.get("name") == name), None)


@pytest.mark.parametrize("policy", ["rl_gym", "rl_lab_v0"])
def test_policy_joints_are_declared_with_their_drives_and_initial_pose(policy: str) -> None:
    pytest.importorskip("xacro", reason="xacro CLI required to render URDF")
    view, request = _request(f"g1[policy={policy}]")
    spec = view.resolve_policy(request.policy)
    drives = request.caps_of(view).drives
    assert spec is not None
    assert drives is not None
    declaration = _plugin(_served(f"g1[policy={policy}]", {"namespace": NAMESPACE}), served_urdf.LEGGED_DRIVE_PLUGIN)
    assert declaration is not None
    assert declaration.get("filename") == served_urdf.LEGGED_DRIVE_LIBRARY
    assert declaration.findtext("command_topic") == f"{NAMESPACE}/{served_urdf.LEGGED_COMMAND_TOPIC}"
    assert declaration.findtext("state_topic") == f"{NAMESPACE}/{served_urdf.LEGGED_STATE_TOPIC}"
    declared = {str(joint.get("name")): joint for joint in declaration.findall("joint")}
    assert list(declared) == list(spec.initial_positions)
    for name, joint in declared.items():
        drive = drives.joint(name)
        assert float(joint.get("kp", "nan")) == pytest.approx(drive.kp)
        assert float(joint.get("kd", "nan")) == pytest.approx(drive.kd)
        assert float(joint.get("effort", "nan")) == pytest.approx(drive.effort)
        assert float(joint.get("initial", "nan")) == pytest.approx(spec.initial_positions[name])


def test_drive_topics_stay_relative_without_a_namespace() -> None:
    pytest.importorskip("xacro", reason="xacro CLI required to render URDF")
    declaration = _plugin(_served("g1[policy=rl_gym]", {}), served_urdf.LEGGED_DRIVE_PLUGIN)
    assert declaration is not None
    assert declaration.findtext("command_topic") == served_urdf.LEGGED_COMMAND_TOPIC
    assert declaration.findtext("state_topic") == served_urdf.LEGGED_STATE_TOPIC


def test_robot_without_a_policy_declares_no_legged_drive() -> None:
    pytest.importorskip("xacro", reason="xacro CLI required to render URDF")
    assert _plugin(_served("jackal", {}), served_urdf.LEGGED_DRIVE_PLUGIN) is None


def test_g1_leaves_unclaimed_joints_free_in_gazebo() -> None:
    pytest.importorskip("xacro", reason="xacro CLI required to render URDF")
    control = _plugin(_served("g1[policy=rl_gym]", {"namespace": NAMESPACE}), GZ_ROS2_CONTROL_PLUGIN)
    assert control is not None
    assert control.findtext("hold_joints") == "false"
