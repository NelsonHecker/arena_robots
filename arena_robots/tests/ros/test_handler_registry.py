"""Tests for arena_rclpy_mixins ClassRegistry, Bringup.task_handlers, and _executor_sleep."""

from __future__ import annotations

import time
import uuid
from collections.abc import Iterator

import pytest

rclpy = pytest.importorskip("rclpy")

from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time


class TestHandlerRegistry:
    def _make_registry(self):
        from arena_rclpy_mixins.registry import ClassRegistry

        return ClassRegistry()

    def test_register_and_get(self):
        reg = self._make_registry()
        loader = lambda: "value_A"  # noqa: E731
        reg.register("key_a")(loader)
        assert reg.get("key_a") == "value_A"

    def test_duplicate_key_raises(self):
        reg = self._make_registry()

        @reg.register("dup_key")
        def _l1():
            return 1

        with pytest.raises(ValueError, match="already registered"):

            @reg.register("dup_key")
            def _l2():
                return 2

    def test_get_missing_raises_key_error(self):
        reg = self._make_registry()
        with pytest.raises(KeyError):
            reg.get("nonexistent")

    def test_loader_called_lazily(self):
        reg = self._make_registry()
        call_count = 0

        @reg.register("lazy_key")
        def _loader():
            nonlocal call_count
            call_count += 1
            return "loaded"

        assert call_count == 0
        reg.get("lazy_key")
        assert call_count == 1

    def test_loader_cached_on_second_get(self):
        reg = self._make_registry()
        call_count = 0

        @reg.register("cache_key")
        def _loader():
            nonlocal call_count
            call_count += 1
            return "value"

        reg.get("cache_key")
        reg.get("cache_key")
        assert call_count == 1

    def test_keys_returns_registered(self):
        reg = self._make_registry()
        reg.register("k1")(lambda: 1)
        reg.register("k2")(lambda: 2)
        assert "k1" in reg.keys()
        assert "k2" in reg.keys()

    def test_register_decorator_returns_loader(self):
        reg = self._make_registry()

        def _loader():
            return 42

        result = reg.register("ret_key")(_loader)
        assert result is _loader


class TestBringupTaskHandlers:
    def test_nav2_declares_goto_pose_handler(self):
        from arena_robots.bringup.mobile.nav2 import Nav2Bringup
        from arena_robots.task_kinds import TaskKind

        assert TaskKind.GOTO_POSE in Nav2Bringup.task_handlers

    def test_none_declares_goto_pose_handler(self):
        from arena_robots.bringup.mobile.none import NoneBringup
        from arena_robots.task_kinds import TaskKind

        assert TaskKind.GOTO_POSE in NoneBringup.task_handlers

    def test_external_declares_goto_pose_handler(self):
        from arena_robots.bringup.mobile.external import ExternalBringup
        from arena_robots.task_kinds import TaskKind

        assert TaskKind.GOTO_POSE in ExternalBringup.task_handlers

    def test_drl_declares_goto_pose_handler(self):
        from arena_robots.bringup.mobile.drl import DrlBringup
        from arena_robots.task_kinds import TaskKind

        assert TaskKind.GOTO_POSE in DrlBringup.task_handlers


class TestExecutorSleep:
    @pytest.fixture
    def paused_sim_node(self) -> Iterator[tuple[Node, SingleThreadedExecutor]]:
        node = Node(f"executor_sleep_{uuid.uuid4().hex[:8]}", parameter_overrides=[Parameter("use_sim_time", value=True)])
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        try:
            yield node, executor
        finally:
            executor.shutdown()
            node.destroy_node()

    def test_wall_true_sleep_ticks_while_sim_time_is_paused(self, paused_sim_node):
        from arena_robots.task_server_handlers import _executor_sleep

        node, executor = paused_sim_node
        task = executor.create_task(_executor_sleep(node, 0.05, wall=True))
        executor.spin_until_future_complete(task, timeout_sec=5.0)
        assert task.done()

    def test_wall_false_sleep_follows_the_node_clock(self, paused_sim_node):
        from rosgraph_msgs.msg import Clock

        from arena_robots.task_server_handlers import _executor_sleep

        node, executor = paused_sim_node
        task = executor.create_task(_executor_sleep(node, 0.05))
        executor.spin_until_future_complete(task, timeout_sec=0.5)
        assert not task.done()

        clock_pub = node.create_publisher(Clock, "/clock", 10)
        deadline = time.monotonic() + 5.0
        seconds = 0
        while not task.done() and time.monotonic() < deadline:
            seconds += 1
            clock_pub.publish(Clock(clock=Time(seconds=seconds).to_msg()))
            executor.spin_once(timeout_sec=0.05)
        assert task.done()

    def test_timer_always_destroyed(self, paused_sim_node):
        from arena_robots.task_server_handlers import _executor_sleep

        node, executor = paused_sim_node
        task = executor.create_task(_executor_sleep(node, 0.05, wall=True))
        executor.spin_until_future_complete(task, timeout_sec=5.0)
        assert task.done()
        assert not list(node.timers)
