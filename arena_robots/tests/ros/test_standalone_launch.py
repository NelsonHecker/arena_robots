"""The standalone launch of a robot as DRIVING.md describes it."""

from __future__ import annotations

from pathlib import Path

DRIVING = Path(__file__).resolve().parents[3] / "DRIVING.md"
LAUNCH = Path(__file__).resolve().parents[2] / "launch" / "standalone.launch.py"


def test_ros2_launch_finds_one_file_for_the_documented_command() -> None:
    from ros2launch.api import get_share_file_path_from_package

    (command,) = [line for line in DRIVING.read_text().splitlines() if line.startswith("ros2 launch arena_robots ")]
    found = get_share_file_path_from_package(package_name="arena_robots", file_name=command.split()[3])
    assert Path(found).parent.parent.name == "arena_robots"


def test_the_standalone_launch_serves_the_tasks_of_its_bringup() -> None:
    from launch import LaunchContext
    from launch.actions import GroupAction, OpaqueFunction
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch_ros.actions import Node

    context = LaunchContext()
    context.launch_configurations.update({"robot": "jackal", "namespace": "jackal_1", "bringup": "none", "cap": "mobile", "use_sim_time": "false", "frame": ""})
    source = PythonLaunchDescriptionSource(str(LAUNCH))
    (compose,) = [e for e in source.get_launch_description(context).entities if isinstance(e, OpaqueFunction)]
    (group,) = compose.execute(context)
    assert isinstance(group, GroupAction)
    assert "task_server" in [e.node_executable for e in group.get_sub_entities() if isinstance(e, Node)]
