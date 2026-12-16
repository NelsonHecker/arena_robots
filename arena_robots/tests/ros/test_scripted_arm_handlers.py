"""Scripted arm task handlers against real latched task phase and driver status topics behind a real action server."""

from __future__ import annotations

import json
import threading
import time
import uuid
from collections.abc import Iterator
from dataclasses import dataclass
from typing import Any

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("arena_robots_msgs")
pytest.importorskip("arena_runtime_msgs")
pytest.importorskip("std_msgs")
pytest.importorskip("sensor_msgs")

from arena_rclpy_mixins.Time import TimeNode
from arena_robots_msgs.action import PlayGesture, ReachPose
from arena_runtime_msgs.msg import PhaseObject, TaskPhase
from rclpy.action import ActionClient, ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer

_LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
_TIMEOUT = 30.0


def _until(predicate, what: str, timeout: float = _TIMEOUT) -> None:
    deadline = time.monotonic() + timeout
    while not predicate():
        assert time.monotonic() < deadline, f"timed out waiting for {what}"
        time.sleep(0.02)


def _wait(future, timeout: float = _TIMEOUT):
    _until(future.done, "future", timeout)
    return future.result()


@dataclass
class Rig:
    client: ActionClient
    mount: str
    named_pose: str
    phase_pub: Any
    status_pub: Any
    kind: str

    def publish_phase(self, episode: int, phase: int, *objects: str) -> None:
        self.phase_pub.publish(TaskPhase(episode=str(episode), phase=phase, kind=self.kind, objects=[PhaseObject(key=PhaseObject.KEY_SUBJECT, name=name) for name in objects]))

    def publish_status(self, state: str, episode: int, phase: int, error: str = "") -> None:
        message = String()
        message.data = json.dumps({"cap": "arm", "instance": "", "episode": episode, "phase": phase, "state": state, "progress": 0.5, "clock": 0.0, "fired": [], "error": error, "default": False})
        self.status_pub.publish(message)


def _build(goal_type: type, action_name: str, handler_type: str, kind: str) -> Iterator[Rig]:
    from arena_robots.bringup import BRINGUPS
    from arena_robots.Robot import RobotIdentifier
    from arena_robots.task_server_handlers.play_gesture.scripted import PlayGestureHandlerScripted
    from arena_robots.task_server_handlers.reach_pose.scripted import ReachPoseHandlerScripted

    handler_cls = {"reach": ReachPoseHandlerScripted, "gesture": PlayGestureHandlerScripted}[handler_type]
    owned = not rclpy.ok()
    if owned:
        rclpy.init()
    ns = f"/scripted_arm_{uuid.uuid4().hex[:8]}"
    node = TimeNode("scripted_arm_handlers", namespace=ns)
    robot = RobotIdentifier("tiago").resolve_sync()
    bringup = BRINGUPS["arm"].get("scripted")(robot=robot, namespace=ns)
    arms = bringup.arms()
    mount, arm = next(iter(arms.items()))
    named_pose = next(iter(arm.named_poses))
    handler = handler_cls(bringup, tf_buffer=Buffer(), node=node)
    group = ReentrantCallbackGroup()
    ActionServer(node, goal_type, f"{ns}/{action_name}", execute_callback=handler.execute, cancel_callback=handler.on_cancel, callback_group=group)
    client = ActionClient(node, goal_type, f"{ns}/{action_name}", callback_group=group)
    instance = bringup.instance_name(mount)
    status_topic = bringup.namespace("script", "arm", instance, "status") if instance else bringup.namespace("script", "arm", "status")
    phase_pub = node.create_publisher(TaskPhase, str(bringup.namespace("task_phase")), _LATCHED)
    status_pub = node.create_publisher(String, str(status_topic), _LATCHED)
    joints_pub = node.create_publisher(JointState, str(bringup.namespace("joint_states")), 10)

    def publish_joints() -> None:
        joints = arm.named_poses[named_pose]
        message = JointState()
        message.name = list(joints)
        message.position = list(joints.values())
        joints_pub.publish(message)

    node.create_timer(0.05, publish_joints)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        assert client.wait_for_server(timeout_sec=_TIMEOUT)
        yield Rig(client, mount, named_pose, phase_pub, status_pub, kind)
    finally:
        executor.shutdown()
        node.destroy_node()
        if owned:
            rclpy.shutdown()


@pytest.fixture
def reach() -> Iterator[Rig]:
    yield from _build(ReachPose, "reach_pose", "reach", "reach_pose")


@pytest.fixture
def gesture() -> Iterator[Rig]:
    yield from _build(PlayGesture, "play_gesture", "gesture", "play_gesture")


def _reach_goal(rig: Rig) -> ReachPose.Goal:
    goal = ReachPose.Goal()
    goal.instance = rig.mount
    goal.named_target = rig.named_pose
    return goal


def _gesture_goal(rig: Rig) -> PlayGesture.Goal:
    goal = PlayGesture.Goal()
    goal.instance = rig.mount
    goal.gesture = "wave"
    return goal


def _run(rig: Rig, goal: Any):
    handle = _wait(rig.client.send_goal_async(goal))
    assert handle.accepted
    return _wait(handle.get_result_async()).result


def test_reach_succeeds_when_the_driver_reports_done(reach: Rig) -> None:
    reach.publish_phase(1, 0)
    reach.publish_status("done", 1, 0)
    result = _run(reach, _reach_goal(reach))
    assert result.status == ReachPose.Result.STATUS_SUCCEEDED


def test_gesture_succeeds_when_the_driver_reports_done(gesture: Rig) -> None:
    gesture.publish_phase(1, 0)
    gesture.publish_status("done", 1, 0)
    result = _run(gesture, _gesture_goal(gesture))
    assert result.status == PlayGesture.Result.STATUS_SUCCEEDED


def test_reach_aborts_with_the_driver_error_when_the_driver_failed(reach: Rig) -> None:
    reach.publish_phase(1, 0)
    reach.publish_status("failed", 1, 0, "missing chain joints")
    result = _run(reach, _reach_goal(reach))
    assert result.status == ReachPose.Result.STATUS_ABORTED
    assert result.reason == "missing chain joints"


def test_gesture_aborts_with_the_driver_error_when_the_driver_failed(gesture: Rig) -> None:
    gesture.publish_phase(1, 0)
    gesture.publish_status("failed", 1, 0, "unknown gesture 'wave'")
    result = _run(gesture, _gesture_goal(gesture))
    assert result.status == PlayGesture.Result.STATUS_ABORTED
    assert result.reason == "unknown gesture 'wave'"


def test_reach_aborts_with_the_idle_reason_when_the_driver_has_no_reference(reach: Rig) -> None:
    reach.publish_phase(1, 0)
    reach.publish_status("idle", 1, 0)
    result = _run(reach, _reach_goal(reach))
    assert result.status == ReachPose.Result.STATUS_ABORTED
    assert result.reason == f"the driver of arm {reach.mount} has no reference for this phase"


def test_gesture_aborts_with_the_idle_reason_when_the_driver_has_no_reference(gesture: Rig) -> None:
    gesture.publish_phase(1, 0)
    gesture.publish_status("idle", 1, 0)
    result = _run(gesture, _gesture_goal(gesture))
    assert result.status == PlayGesture.Result.STATUS_ABORTED
    assert result.reason == f"the driver of arm {gesture.mount} has no reference for this phase"


def test_gesture_is_superseded_when_the_active_phase_changes(gesture: Rig) -> None:
    gesture.publish_phase(1, 0)
    gesture.publish_status("active", 1, 0)
    feedback: list = []
    handle = _wait(gesture.client.send_goal_async(_gesture_goal(gesture), feedback_callback=feedback.append))
    assert handle.accepted
    _until(lambda: bool(feedback), "feedback from the active phase")
    gesture.publish_phase(1, 1)
    result = _wait(handle.get_result_async()).result
    assert result.status == PlayGesture.Result.STATUS_CANCELED
    assert result.reason == "active phase changed"


def test_reach_is_superseded_when_the_active_phase_changes(reach: Rig) -> None:
    reach.publish_phase(1, 0)
    reach.publish_status("active", 1, 0)
    feedback: list = []
    handle = _wait(reach.client.send_goal_async(_reach_goal(reach), feedback_callback=feedback.append))
    assert handle.accepted
    _until(lambda: bool(feedback), "feedback from the active phase")
    reach.publish_phase(2, 0)
    result = _wait(handle.get_result_async()).result
    assert result.status == ReachPose.Result.STATUS_CANCELED
    assert result.reason == "active phase changed"


def test_a_finished_phase_sent_again_with_other_objects_does_not_finish_the_next_reach(reach: Rig) -> None:
    reach.publish_phase(1, 0)
    reach.publish_status("done", 1, 0)
    assert _run(reach, _reach_goal(reach)).status == ReachPose.Result.STATUS_SUCCEEDED
    time.sleep(1.5)
    reach.publish_phase(1, 0, "mug")
    time.sleep(0.2)
    feedback: list = []
    handle = _wait(reach.client.send_goal_async(_reach_goal(reach), feedback_callback=feedback.append))
    result = handle.get_result_async()
    time.sleep(0.5)
    assert not result.done()
    reach.publish_phase(1, 1, "mug")
    reach.publish_status("active", 1, 1)
    _until(lambda: bool(feedback), "feedback from the next phase")
    reach.publish_status("failed", 1, 1, "stuck")
    assert _wait(result).result.reason == "stuck"
