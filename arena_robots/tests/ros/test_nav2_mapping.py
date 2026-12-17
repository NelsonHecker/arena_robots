"""Mapping modes of the nav2 adapter launch: the env's map server, or slam_toolbox mapping from the lidar while driving."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest
import yaml

NAV2_LAUNCH = Path(__file__).resolve().parents[2] / "launch" / "adapters" / "mobile" / "nav2.launch.py"
NAMESPACE = "/arena/env_0/arena_env_node/jackal"
ENV_NODE = "/arena/env_0/arena_env_node"
MANAGER = "lifecycle_manager_navigation"


def _entities(mapping: str, scan_topic: str = f"{NAMESPACE}/lidar", *, planner_only: str = "true", train_mode: str = "true", params_overlay: str = "", composition: str = "false", sensors: bool = False, log_level: str = "") -> tuple[list, object]:
    from arena_bringup.extensions.NodeLogLevelExtension import SetGlobalLogLevelAction
    from arena_robots.bringup.mobile.nav2 import Nav2Bringup
    from arena_robots.Robot import RobotIdentifier
    from launch import LaunchContext
    from launch.actions import OpaqueFunction

    spec = importlib.util.spec_from_file_location("nav2_adapter_launch", NAV2_LAUNCH)
    assert spec is not None
    assert spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    ld = module.generate_launch_description()
    context = LaunchContext()
    context.launch_configurations.update(
        {
            "robot": "jackal",
            "namespace": NAMESPACE,
            "frame": "env_0/jackal/",
            "use_sim_time": "true",
            "global_planner": "navfn",
            "local_planner": "dwb",
            "inter_planner": "empty",
            "planner_only": planner_only,
            "train_mode": train_mode,
            "arena_env_node": ENV_NODE,
            "env_namespace": "",
            "sensors_json": "[]",
            "params_overlay": params_overlay,
            "agent": "",
            "mapping": mapping,
            "composition": composition,
            "scan_topic": scan_topic,
            "mobile_caps": Nav2Bringup(RobotIdentifier("jackal").resolve_sync(), NAMESPACE).planner_launch_arguments()["mobile_caps"],
            "base_frame": "base_link",
        }
    )
    if sensors:
        context.launch_configurations.update(Nav2Bringup(RobotIdentifier("jackal").resolve_sync(), NAMESPACE).planner_launch_arguments())
    if log_level:
        SetGlobalLogLevelAction(log_level).execute(context)
    (setup,) = [e for e in ld.entities if isinstance(e, OpaqueFunction)]
    return list(setup.execute(context)), context


def _params(node: object, context: object) -> dict:
    from launch.substitutions import TextSubstitution
    from launch_ros.actions import Node

    assert isinstance(node, Node)
    node._perform_substitutions(context)
    cmd = ["".join(s.text for s in part) if all(isinstance(s, TextSubstitution) for s in part) else None for part in node.cmd]
    (root,) = yaml.safe_load(Path(str(cmd[cmd.index("--params-file") + 1])).read_text()).values()
    return root


def _node(entities: list, executable: str) -> object:
    from launch.actions import GroupAction
    from launch_ros.actions import Node

    nodes = [e for e in entities if isinstance(e, Node)] + [e for g in entities if isinstance(g, GroupAction) for e in g.get_sub_entities() if isinstance(e, Node)]
    (found,) = [n for n in nodes if n.node_executable == executable]
    return found


def _remaps(entities: list) -> list[str]:
    from launch.actions import GroupAction
    from launch_ros.actions import SetRemap

    return ["".join(part.text for part in e._SetRemap__src) for g in entities if isinstance(g, GroupAction) for e in g.get_sub_entities() if isinstance(e, SetRemap)]


def _static_map_topic(mapping: str) -> str:
    entities, context = _entities(mapping)
    return _params(_node(entities, "planner_server"), context)["global_costmap"]["global_costmap"]["ros__parameters"]["static_layer"]["map_topic"]


def test_static_mapping_reads_the_env_map_server():
    assert _static_map_topic("static") == f"{ENV_NODE}/map"


def test_slam_mapping_reads_the_robots_own_map():
    assert _static_map_topic("slam") == f"{NAMESPACE}/map"


def test_static_mapping_starts_no_slam():
    entities, _ = _entities("static")
    with pytest.raises(ValueError):
        _node(entities, "async_slam_toolbox_node")


def test_slam_maps_from_the_lidar_and_leaves_the_tf_to_the_simulator():
    entities, context = _entities("slam")
    params = _params(_node(entities, "async_slam_toolbox_node"), context)["slam_toolbox"]["ros__parameters"]
    assert params["scan_topic"] == f"{NAMESPACE}/lidar"
    assert params["odom_frame"] == "map"
    assert params["base_frame"] == "env_0/jackal/base_link"
    assert params["map_frame"] == "map"
    assert params["transform_publish_period"] == 0.0
    assert params["use_scan_matching"] is False


def _managed(mapping: str, *, planner_only: str = "true", composition: str = "false") -> list[str]:
    from launch.substitutions import TextSubstitution
    from launch_ros.actions import Node

    entities, context = _entities(mapping, planner_only=planner_only, composition=composition)
    manager = _node(entities, "lifecycle_manager")
    assert isinstance(manager, Node)
    manager._perform_substitutions(context)
    cmd = ["".join(s.text for s in part) if all(isinstance(s, TextSubstitution) for s in part) else "" for part in manager.cmd]
    files = [cmd[i + 1] for i, arg in enumerate(cmd) if arg == "--params-file"]
    found = [params["node_names"] for path in files for root in yaml.load(Path(path).read_text(), Loader=yaml.FullLoader).values() for params in [root.get("ros__parameters", {})] if "node_names" in params]
    (names,) = found
    return list(names)


def test_the_lifecycle_manager_brings_slam_up_before_the_planner():
    entities, context = _entities("slam")
    params = _params(_node(entities, "async_slam_toolbox_node"), context)["slam_toolbox"]["ros__parameters"]
    assert params["use_lifecycle_manager"] is True
    names = _managed("slam")
    assert names.index("slam_toolbox") < names.index("planner_server")


def test_slam_publishes_its_map_in_the_robot_namespace():
    from launch_ros.actions import Node

    entities, context = _entities("slam")
    slam = _node(entities, "async_slam_toolbox_node")
    assert isinstance(slam, Node)
    slam._perform_substitutions(context)
    remaps = dict(slam.expanded_remapping_rules or [])
    assert remaps["/map"] == f"{NAMESPACE}/map"
    assert remaps["/map_metadata"] == f"{NAMESPACE}/map_metadata"


def test_static_mapping_manages_no_slam():
    assert "slam_toolbox" not in _managed("static")


def test_slam_mapping_keeps_nav2_off_the_env_map():
    assert "map" not in _remaps(_entities("slam")[0])
    assert "map" in _remaps(_entities("static")[0])


def test_slam_without_a_laserscan_is_refused():
    with pytest.raises(ValueError, match="laserscan"):
        _entities("slam", scan_topic="")


def test_an_unknown_mapping_mode_is_refused():
    with pytest.raises(ValueError, match="none of"):
        _entities("octomap")


def test_the_scan_topic_is_the_first_laserscan_with_its_namespace():
    from arena_robots.bringup.mobile.nav2 import scan_topic
    from arena_robots.Sensor import SensorSpec, SensorType

    sensors = [
        SensorSpec(name="imu", type=SensorType.IMU, topic="${namespace}/imu/data", frame="imu_link"),
        SensorSpec(name="lidar", type=SensorType.LASERSCAN, topic="${namespace}/lidar", frame="lidar_link"),
        SensorSpec(name="rear", type=SensorType.LASERSCAN, topic="${namespace}/rear", frame="rear_link"),
    ]
    assert scan_topic(sensors, NAMESPACE) == f"{NAMESPACE}/lidar"
    assert scan_topic(sensors[:1], NAMESPACE) == ""


def _all_params(node: object, context: object, name: str) -> dict:
    """The parameters `name` ends up with, later params files overriding earlier ones."""
    from launch.substitutions import TextSubstitution
    from launch_ros.actions import Node

    assert isinstance(node, Node)
    node._perform_substitutions(context)
    cmd = ["".join(s.text for s in part) if all(isinstance(s, TextSubstitution) for s in part) else "" for part in node.cmd]
    merged: dict = {}
    for path in [cmd[i + 1] for i, arg in enumerate(cmd) if arg == "--params-file"]:
        for root in yaml.load(Path(path).read_text(), Loader=yaml.FullLoader).values():
            merged.update(root.get("ros__parameters") or root.get(name, {}).get("ros__parameters", {}))
    return merged


def _collision_out(train_mode: str, params_overlay: str = "") -> str:
    entities, context = _entities("static", planner_only="false", train_mode=train_mode, params_overlay=params_overlay)
    return _all_params(_node(entities, "collision_monitor"), context, "collision_monitor")["cmd_vel_out_topic"]


def test_collision_monitor_feeds_the_unstamper_outside_train_mode():
    assert _collision_out("false") == "cmd_vel_monitored"


def test_collision_monitor_output_goes_to_the_sink_in_train_mode():
    assert _collision_out("true") == "cmd_vel_sink"


def test_an_overlay_cannot_put_collision_monitor_on_the_public_cmd_vel(tmp_path):
    overlay = tmp_path / "overlay.yaml"
    overlay.write_text(yaml.safe_dump({"collision_monitor": {"ros__parameters": {"cmd_vel_out_topic": "cmd_vel"}}, "substitutions": {"cmd_vel_out_topic": "cmd_vel"}}))
    assert _collision_out("false", str(overlay)) == "cmd_vel_monitored"


def _helpers(**kwargs: object) -> dict:
    from arena_robots.bringup.mobile.nav2 import Nav2Bringup
    from arena_robots.Robot import RobotIdentifier

    robot = RobotIdentifier("jackal").resolve_sync()
    return {helper.name: helper for helper in Nav2Bringup(robot, NAMESPACE).helpers(frame="env_0/jackal/", sensors=robot.effective_sensors({}), **kwargs)}


def test_the_unstamper_follows_sim_time_from_monitored_to_the_public_cmd_vel():
    unstamper = _helpers(use_sim_time=True)["twist_unstamper"]
    assert unstamper.parameters == {"use_sim_time": True}
    assert unstamper.remappings == {"cmd_vel_in": "cmd_vel_monitored", "cmd_vel_out": "cmd_vel"}


def test_train_mode_starts_no_unstamper():
    assert list(_helpers(train_mode=True)) == ["clearance_speed_relay"]


def test_the_clearance_relay_reads_the_limit_the_collision_monitor_enforces():
    from launch import LaunchContext

    helpers = _helpers(use_sim_time=True)
    (root,) = yaml.safe_load(Path(helpers["clearance_speed_relay"].parameters.evaluate(LaunchContext())).read_text()).values()
    relay = root["clearance_speed_relay"]["ros__parameters"]
    assert relay["use_sim_time"] is True
    cap = root["collision_monitor"]["ros__parameters"]["ClearanceLimit"]["linear_limit"]
    top = root["velocity_smoother"]["ros__parameters"]["max_velocity"][0]
    assert relay["limit_percentage"] == pytest.approx(100.0 * cap / top)


def _launch_nodes(entities: list) -> list:
    from launch.actions import GroupAction
    from launch_ros.actions import Node

    return [e for g in entities if isinstance(g, GroupAction) for e in g.get_sub_entities() if isinstance(e, Node)]


def _load_requests(entities: list, context: object) -> dict:
    """The load request of every component of the nav2 container, with the group's remaps and the robot namespace applied."""
    from launch.actions import GroupAction
    from launch_ros.actions import ComposableNodeContainer, PushRosNamespace, SetRemap
    from launch_ros.actions.load_composable_nodes import get_composable_node_load_request

    PushRosNamespace(NAMESPACE).execute(context)
    for group in [e for e in entities if isinstance(e, GroupAction)]:
        for entity in group.get_sub_entities():
            if isinstance(entity, SetRemap):
                entity.execute(context)
    (container,) = [n for n in _launch_nodes(entities) if isinstance(n, ComposableNodeContainer)]
    descriptions = container._ComposableNodeContainer__composable_node_descriptions
    return {r.node_name: r for r in (get_composable_node_load_request(d, context) for d in descriptions)}


def _separate(entities: list, context: object) -> dict:
    nodes = {}
    for node in _launch_nodes(entities):
        node._perform_substitutions(context)
        nodes[node.node_name.rsplit("/", 1)[-1]] = node
    return nodes


@pytest.mark.parametrize("train_mode", ["false", "true"])
def test_the_container_holds_the_servers_and_their_manager_with_the_remaps_of_the_separate_nodes(train_mode):
    managed = _managed("static", planner_only="false")
    separate = _separate(*_entities("static", planner_only="false", train_mode=train_mode, sensors=True))
    requests = _load_requests(*_entities("static", planner_only="false", train_mode=train_mode, composition="true", sensors=True))
    assert list(requests) == [*managed, MANAGER]
    for name, request in requests.items():
        assert request.node_namespace == NAMESPACE
        own = [rule for rule in request.remap_rules if not rule.startswith(("map:=", "map_server:="))]
        assert own == [f"{src}:={dst}" for src, dst in separate[name].expanded_remapping_rules or []]
        assert f"map:={ENV_NODE}/map" in request.remap_rules


@pytest.mark.parametrize("train_mode", ["false", "true"])
def test_a_component_gets_the_parameters_of_the_separate_node(train_mode):
    from rclpy.parameter import parameter_value_to_python

    entities, context = _entities("static", planner_only="false", train_mode=train_mode, sensors=True)
    separate = {name: _all_params(node, context, name) for name, node in _separate(entities, context).items() if name in {*_managed("static", planner_only="false"), MANAGER}}
    requests = _load_requests(*_entities("static", planner_only="false", train_mode=train_mode, composition="true", sensors=True))
    assert set(requests) == set(separate)
    for name, request in requests.items():
        composed = {p.name: parameter_value_to_python(p.value) for p in request.parameters}
        assert composed == _flat(separate[name])


def _flat(params: dict, prefix: str = "") -> dict:
    flat: dict = {}
    for key, value in params.items():
        flat.update(_flat(value, f"{prefix}{key}.") if isinstance(value, dict) else {f"{prefix}{key}": list(value) if isinstance(value, tuple) else value})
    return flat


def test_the_container_keeps_the_costmap_parameters():
    from launch_ros.actions import ComposableNodeContainer

    entities, context = _entities("static", planner_only="false", composition="true")
    (container,) = [n for n in _launch_nodes(entities) if isinstance(n, ComposableNodeContainer)]
    params = _params(container, context)
    assert params["global_costmap"]["global_costmap"]["ros__parameters"]["static_layer"]["map_topic"] == f"{ENV_NODE}/map"
    assert "local_costmap" in params["local_costmap"]


def test_planner_only_composes_the_planner_alone():
    entities, context = _entities("static", composition="true")
    assert list(_load_requests(entities, context)) == ["planner_server", MANAGER]


def test_composed_servers_and_their_costmaps_keep_their_log_levels():
    from launch.substitutions import TextSubstitution
    from launch_ros.actions import ComposableNodeContainer

    entities, context = _entities("static", planner_only="false", composition="true", log_level="{**/planner_server:info, **/collision_monitor:debug, error}")
    (container,) = [n for n in _launch_nodes(entities) if isinstance(n, ComposableNodeContainer)]
    container._perform_substitutions(context)
    words = ["".join(s.text for s in part) for part in container.cmd if all(isinstance(s, TextSubstitution) for s in part)]
    levels = dict(words[i + 1].split(":=") for i, word in enumerate(words) if word == "--log-level")
    assert levels["planner_server"] == levels["global_costmap.global_costmap"] == "info"
    assert levels["collision_monitor"] == "debug"
    assert levels["controller_server"] == levels["local_costmap.local_costmap"] == "error"
