from __future__ import annotations

import json
import math
from typing import TYPE_CHECKING, Any

import rclpy.time
from arena_robots_msgs.action import ReachPose
from arena_runtime_msgs.msg import TaskPhase
from geometry_msgs.msg import PoseStamped
from rclpy.clock import Clock
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import TransformException

from arena_robots.task_server_handlers import TaskHandler

if TYPE_CHECKING:
    from collections.abc import Callable

    from arena_rclpy_mixins.Time import TimeNode
    from rclpy.action.server import ServerGoalHandle
    from tf2_ros import Buffer

    from arena_robots.bringup.arm.scripted import ScriptedArmBringup
    from arena_robots.caps import ArmSpec

_LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
_POLL_S = 0.1
_PHASE_WAIT_S = 5.0
_PHASE_FRESH_S = 1.0
_SETTLE_S = 2.0
_STALL_WALL_S = 60.0
_DEFAULT_TOLERANCE = 0.05
CLOCK_STALLED = "sim clock stalled"


class ClockStalled(Exception):
    """Raised when sim time did not advance within the wall-clock backstop."""


async def sim_sleep(node: TimeNode, seconds: float) -> None:
    """Sleeps on the node's clock, raising ClockStalled when it does not tick within the wall backstop."""
    gate: Future = Future()

    def _tick() -> None:
        if not gate.done():
            gate.set_result(True)

    def _stalled() -> None:
        if not gate.done():
            gate.set_result(False)

    sim_timer = node.create_timer(seconds, _tick)
    wall_timer = node.create_timer(_STALL_WALL_S, _stalled, clock=Clock())
    try:
        ticked = await gate
    finally:
        node.destroy_timer(sim_timer)
        node.destroy_timer(wall_timer)
    if not ticked:
        raise ClockStalled(CLOCK_STALLED)


class ScriptedArmHandler[GoalT, FeedbackT, ResultT](TaskHandler[GoalT, FeedbackT, ResultT]):
    """Holds an arm action open until the arm driver reports the active phase done or failed."""

    def __init__(self, bringup: ScriptedArmBringup, *, tf_buffer: Buffer, node: TimeNode) -> None:
        self._bringup = bringup
        self._tf_buffer = tf_buffer
        self._node = node
        self._phase: TaskPhase | None = None
        self._phase_at = -math.inf
        self._status: dict[str, dict[str, Any]] = {}
        self._positions: dict[str, float] = {}
        self._active_token: object | None = None
        node.create_subscription(TaskPhase, str(bringup.namespace("task_phase")), self._on_task_phase, _LATCHED)
        node.create_subscription(JointState, str(bringup.namespace("joint_states")), self._on_joint_states, 10)
        for mount in bringup.arms():
            instance = bringup.instance_name(mount)
            topic = bringup.namespace("script", "arm", instance, "status") if instance else bringup.namespace("script", "arm", "status")
            node.create_subscription(String, str(topic), self._status_callback(mount), _LATCHED)

    def _on_task_phase(self, msg: TaskPhase) -> None:
        last = self._phase
        self._phase = msg
        if last is None or (last.episode, last.phase, last.has_goal, last.goal) != (msg.episode, msg.phase, msg.has_goal, msg.goal):
            self._phase_at = self._now()

    def _now(self) -> float:
        return self._node.get_clock().now().nanoseconds * 1e-9

    def _status_callback(self, mount: str) -> Callable[[String], None]:
        def on_status(msg: String) -> None:
            self._status[mount] = json.loads(msg.data)

        return on_status

    def _on_joint_states(self, msg: JointState) -> None:
        self._positions.update(zip(msg.name, msg.position, strict=False))

    def resolve_arm(self, instance: str) -> tuple[str, ArmSpec] | str:
        """The mount and spec the goal names, or the abort reason."""
        arms = self._bringup.arms()
        if instance:
            if instance not in arms:
                return f"unknown arm instance {instance!r}, available: {sorted(arms)}"
            return instance, arms[instance]
        if len(arms) != 1:
            return f"'instance' required, multiple arms available: {sorted(arms)}"
        ((mount, arm),) = arms.items()
        return mount, arm

    async def active_phase(self, kind: str) -> TaskPhase | None:
        """The message of the active phase once it names ``kind``, None when none arrives within the wait."""
        goal_at = self._now()
        deadline = goal_at + _PHASE_WAIT_S
        while True:
            phase = self._phase
            matches = phase is not None and phase.phase >= 0 and phase.kind == kind
            if matches and self._phase_at >= goal_at - _PHASE_FRESH_S:
                return phase
            if self._now() >= deadline:
                return phase if matches else None
            await sim_sleep(self._node, _POLL_S)

    async def hold(self, goal_handle: ServerGoalHandle, mount: str, feedback: type[FeedbackT], kind: str) -> tuple[str, str]:
        """Waits for the arm status of the active phase, returns (done|failed|canceled|superseded|preempted, reason)."""
        try:
            return await self._hold(goal_handle, mount, feedback, kind)
        except ClockStalled:
            return "failed", CLOCK_STALLED

    async def _hold(self, goal_handle: ServerGoalHandle, mount: str, feedback: type[FeedbackT], kind: str) -> tuple[str, str]:
        phase = await self.active_phase(kind)
        if phase is None:
            return "failed", f"no {kind} phase is active"
        key = (int(phase.episode), phase.phase)
        started = False
        token = object()
        self._active_token = token
        try:
            while True:
                if self._active_token is not token:
                    goal_handle.abort()
                    return "superseded", "superseded by new goal"
                if not goal_handle.is_active:
                    return "preempted", "goal preempted"
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return "canceled", "goal canceled"
                current = self._phase
                if current is not None and (int(current.episode), current.phase) != key and not started and current.kind == kind and current.phase >= 0:
                    key = (int(current.episode), current.phase)
                if current is None or (int(current.episode), current.phase) != key:
                    goal_handle.abort()
                    return "superseded", "active phase changed"
                status = self._status.get(mount)
                started = started or (status is not None and (status["episode"], status["phase"]) == key)
                if status is not None and (status["episode"], status["phase"]) == key:
                    if status["state"] == "done":
                        return "done", ""
                    if status["state"] == "failed":
                        return "failed", status["error"]
                    if status["state"] == "idle":
                        return "failed", f"the driver of arm {mount} has no reference for this phase"
                    fb = feedback()
                    fb.state = "EXECUTING"  # pyright: ignore[reportAttributeAccessIssue]
                    fb.progress = float(status["progress"])  # pyright: ignore[reportAttributeAccessIssue]
                    goal_handle.publish_feedback(fb)
                await sim_sleep(self._node, _POLL_S)
        finally:
            if self._active_token is token:
                self._active_token = None

    def worst_joint(self, target: dict[str, float]) -> tuple[str, float] | None:
        """The joint of ``target`` farthest from the latest joint states, None without joint states for it."""
        worst: tuple[str, float] | None = None
        for joint, position in target.items():
            if joint not in self._positions:
                return joint, math.inf
            error = abs(self._positions[joint] - position)
            if worst is None or error > worst[1]:
                worst = (joint, error)
        return worst


class ReachPoseHandlerScripted(ScriptedArmHandler[ReachPose.Goal, ReachPose.Feedback, ReachPose.Result]):
    async def execute(self, goal_handle: ServerGoalHandle) -> ReachPose.Result:
        arena_goal: ReachPose.Goal = goal_handle.request
        result = ReachPose.Result()

        resolved = self.resolve_arm(arena_goal.instance)
        if isinstance(resolved, str):
            goal_handle.abort()
            result.status = ReachPose.Result.STATUS_ABORTED
            result.reason = resolved
            return result
        mount, arm = resolved

        if arena_goal.named_target and arena_goal.named_target not in arm.named_poses:
            goal_handle.abort()
            result.status = ReachPose.Result.STATUS_UNKNOWN_NAMED
            result.reason = f"named pose {arena_goal.named_target!r} not in caps/arm.yaml.named_poses"
            return result

        outcome, reason = await self.hold(goal_handle, mount, ReachPose.Feedback, "reach_pose")
        if outcome in ("canceled", "superseded", "preempted"):
            result.status = ReachPose.Result.STATUS_CANCELED
            result.reason = reason
            return result
        if outcome == "failed":
            goal_handle.abort()
            result.status = ReachPose.Result.STATUS_ABORTED
            result.reason = reason
            return result

        tolerance = float(arena_goal.position_tolerance) or _DEFAULT_TOLERANCE
        settle_until = self._now() + _SETTLE_S
        while True:
            failure, note = "", ""
            if arena_goal.named_target:
                worst = self.worst_joint(arm.named_poses[arena_goal.named_target])
                if worst is not None and worst[1] > tolerance:
                    failure = f"joint {worst[0]} is {worst[1]:.3f} rad from named pose {arena_goal.named_target!r}, tolerance {tolerance}"
            else:
                failure, note = self._check_cartesian(arena_goal, arm, tolerance, result)
            if not failure or self._now() >= settle_until:
                break
            try:
                await sim_sleep(self._node, _POLL_S)
            except ClockStalled:
                failure = CLOCK_STALLED
                break

        if failure:
            goal_handle.abort()
            result.status = ReachPose.Result.STATUS_ABORTED
            result.reason = failure
            return result
        goal_handle.succeed()
        result.status = ReachPose.Result.STATUS_SUCCEEDED
        result.reason = note
        return result

    def _check_cartesian(self, arena_goal: ReachPose.Goal, arm: ArmSpec, tolerance: float, result: ReachPose.Result) -> tuple[str, str]:
        """The (failure, note) of comparing the arm tip with the target."""
        not_checked = "scripted, cartesian target not checked"
        try:
            tip_link = self._bringup.frame + arm.tip_link
        except ValueError:
            return "", not_checked
        if arena_goal.relative:
            return "", not_checked
        frame = arena_goal.target.header.frame_id
        try:
            transform = self._tf_buffer.lookup_transform(frame, tip_link, rclpy.time.Time())
        except TransformException:
            return f"no transform from {tip_link!r} to {frame!r}", ""
        tip = transform.transform.translation
        target = arena_goal.target.pose.position
        distance = math.dist((tip.x, tip.y, tip.z), (target.x, target.y, target.z))
        final = PoseStamped()
        final.header = transform.header
        final.pose.position.x, final.pose.position.y, final.pose.position.z = tip.x, tip.y, tip.z
        final.pose.orientation = transform.transform.rotation
        result.final_pose = final
        if distance > tolerance:
            return f"arm tip {tip_link!r} is {distance:.3f} m from the target, tolerance {tolerance}", ""
        return "", ""
