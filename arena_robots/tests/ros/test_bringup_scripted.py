from __future__ import annotations

import json


def _bringup(cap: str = "mobile", robot_name: str = "jackal") -> object:
    from arena_robots.bringup import BRINGUPS
    from arena_robots.Robot import RobotIdentifier

    robot = RobotIdentifier(robot_name).resolve_sync()
    return BRINGUPS[cap].get("scripted")(robot=robot, namespace=f"/arena/env_0/arena_env_node/{robot_name}")


def _launch(bringup: object) -> list:
    return bringup._launch_actions(frame="env_0/tiago/", env_namespace="/arena/env_0", arena_env_node="/arena/env_0/arena_env_node")


def test_scripted_bringup_is_registered_with_the_goal_window_handler() -> None:
    from arena_robots.task_kinds import TaskKind
    from arena_robots.task_server_handlers.goto_pose._passthrough import GotoPoseHandlerScripted

    bringup = _bringup()
    assert bringup.kind == "scripted"
    assert bringup.task_handlers[TaskKind.GOTO_POSE]() is GotoPoseHandlerScripted
    assert GotoPoseHandlerScripted._PROXY_BEAT is False


def test_scripted_bringup_launches_one_driver_node() -> None:
    from launch_ros.actions import Node

    actions = _bringup()._launch_actions(frame="env_0/jackal/", env_namespace="/arena/env_0", arena_env_node="/arena/env_0/arena_env_node")
    assert len(actions) == 1
    assert isinstance(actions[0], Node)
    assert actions[0].node_package == "arena_script"
    assert actions[0].node_executable == "driver"


def test_scripted_driver_parameters_carry_topics_frame_and_robot_limits() -> None:
    bringup = _bringup()
    params = bringup.driver_parameters(frame="env_0/jackal/", env_namespace="/arena/env_0/", arena_env_node="/arena/env_0/arena_env_node")
    mobile = bringup.caps.mobile
    assert "script" not in params
    assert "mounts" not in params
    assert params["cap"] == "mobile"
    assert params["instance"] == ""
    assert params["task_phase_topic"].endswith("/jackal/task_phase")
    assert params["status_topic"].endswith("/jackal/script/mobile/status")
    assert params["command_topic"].endswith("/jackal/cmd_vel")
    assert params["peds_topic"] == "/arena/env_0/arena_peds"
    assert params["env_node"] == "/arena/env_0/arena_env_node"
    assert params["env_namespace"] == "/arena/env_0/"
    assert params["task_pose_topic"].endswith("/jackal/task_pose")
    assert params["base_frame"] == "env_0/jackal/" + bringup.robot.model_params.base_frame
    assert params["v_max"] == mobile.velocity_limits.linear.max
    assert params["a_max"] == mobile.acceleration_limits.linear
    assert params["holonomic"] == mobile.is_holonomic


def test_scripted_base_without_acceleration_limits_ramps_to_its_top_speed() -> None:
    bringup = _bringup(robot_name="turtlebot")
    mobile = bringup.caps.mobile
    assert mobile.acceleration_limits is None
    params = bringup.driver_parameters(frame="env_0/turtlebot/", env_namespace="/arena/env_0/", arena_env_node="/arena/env_0/arena_env_node")
    assert params["a_max"] == mobile.velocity_limits.linear.max / 0.5
    assert params["alpha_max"] == mobile.velocity_limits.angular.max / 0.5


def test_scripted_arm_bringup_is_registered_and_launches_one_driver_per_arm() -> None:
    from launch_ros.actions import Node

    from arena_robots.task_kinds import TaskKind
    from arena_robots.task_server_handlers.play_gesture.scripted import PlayGestureHandlerScripted
    from arena_robots.task_server_handlers.reach_pose.scripted import ReachPoseHandlerScripted

    bringup = _bringup("arm", "tiago")
    assert bringup.kind == "scripted"
    assert bringup.task_handlers[TaskKind.REACH_POSE]() is ReachPoseHandlerScripted
    assert bringup.task_handlers[TaskKind.PLAY_GESTURE]() is PlayGestureHandlerScripted
    actions = _launch(bringup)
    arms = bringup.arms()
    assert len(actions) == len(arms)
    assert all(isinstance(action, Node) and action.node_executable == "driver" for action in actions)
    (mount, arm), *_ = arms.items()
    params = bringup.driver_parameters(mount, frame="env_0/tiago/", env_namespace="/arena/env_0", arena_env_node="/arena/env_0/arena_env_node")
    assert params["cap"] == "arm"
    assert params["command_topic"] == f"/arena/env_0/arena_env_node/tiago/{arm.controller}/joint_trajectory"
    assert params["joint_states_topic"].endswith("/tiago/joint_states")
    assert params["chain"] == arm.chain
    assert params["mount"] == mount
    assert params["mounts"] == list(arms)
    assert json.loads(params["named_poses"]) == arm.named_poses
    assert json.loads(params["gestures"]) == {name: {"keyframes": [{"pose": kf.pose, "t": kf.t} for kf in spec.keyframes], "interp": spec.interp} for name, spec in arm.gestures.items()}
    assert params["instance"] == ("" if len(arms) == 1 else mount)
    assert params["status_topic"].endswith("/tiago/script/arm/status" if len(arms) == 1 else f"/tiago/script/arm/{mount}/status")


def test_scripted_gripper_bringup_is_registered_and_launches_one_driver_per_gripper() -> None:
    from launch_ros.actions import Node

    from arena_robots.actuators import gripper_topic

    bringup = _bringup("gripper", "tiago")
    assert bringup.kind == "scripted"
    grippers = bringup.caps.gripper
    actions = _launch(bringup)
    assert len(actions) == len(grippers)
    assert all(isinstance(action, Node) and action.node_executable == "driver" for action in actions)
    (mount, spec), *_ = grippers.items()
    params = bringup.driver_parameters(mount, frame="env_0/tiago/", env_namespace="/arena/env_0", arena_env_node="/arena/env_0/arena_env_node")
    assert params["cap"] == "gripper"
    assert params["command_topic"] == gripper_topic("/arena/env_0/arena_env_node/tiago", mount)
    assert params["open_position"] == spec.positions["open"]
    assert params["close_position"] == spec.positions["close"]
    assert params["max_effort"] == spec.max_effort


def test_scripted_lift_bringup_is_registered_and_launches_one_driver_per_lift() -> None:
    from launch_ros.actions import Node

    from arena_robots.actuators import lift_topic

    bringup = _bringup("lift", "tiago")
    assert bringup.kind == "scripted"
    lifts = bringup.caps.lift
    actions = _launch(bringup)
    assert len(actions) == len(lifts)
    assert all(isinstance(action, Node) and action.node_executable == "driver" for action in actions)
    (mount, _), *_ = lifts.items()
    params = bringup.driver_parameters(mount, frame="env_0/tiago/", env_namespace="/arena/env_0", arena_env_node="/arena/env_0/arena_env_node")
    assert params["cap"] == "lift"
    assert params["command_topic"] == lift_topic("/arena/env_0/arena_env_node/tiago", mount)
