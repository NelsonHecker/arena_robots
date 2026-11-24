from __future__ import annotations

from typing import TYPE_CHECKING

from arena_robots_msgs.action import PlayGesture

from arena_robots.task_server_handlers.reach_pose.scripted import ScriptedArmHandler

if TYPE_CHECKING:
    from rclpy.action.server import ServerGoalHandle


class PlayGestureHandlerScripted(ScriptedArmHandler[PlayGesture.Goal, PlayGesture.Feedback, PlayGesture.Result]):
    async def execute(self, goal_handle: ServerGoalHandle) -> PlayGesture.Result:
        arena_goal: PlayGesture.Goal = goal_handle.request
        result = PlayGesture.Result()

        resolved = self.resolve_arm(arena_goal.instance)
        if isinstance(resolved, str):
            goal_handle.abort()
            result.status = PlayGesture.Result.STATUS_ABORTED
            result.reason = resolved
            return result
        mount, _ = resolved

        outcome, reason = await self.hold(goal_handle, mount, PlayGesture.Feedback, "play_gesture")
        result.reason = reason
        if outcome in ("canceled", "superseded", "preempted"):
            result.status = PlayGesture.Result.STATUS_CANCELED
        elif outcome == "failed":
            goal_handle.abort()
            result.status = PlayGesture.Result.STATUS_ABORTED
        else:
            goal_handle.succeed()
            result.status = PlayGesture.Result.STATUS_SUCCEEDED
        return result
