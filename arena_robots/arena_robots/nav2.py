"""Nav2 launch helpers."""

import json
import math
import tempfile
import typing
from pathlib import Path

import launch
import launch.logging
import launch.utilities
import yaml
from arena_bringup.future import PythonExpression
from arena_bringup.substitutions import YAMLDropSubstitution, YAMLFileSubstitution, YAMLMergeSubstitution, YAMLReplaceSubstitution, YAMLRetrieveSubstitution, YAMLSelectSubstitution
from launch.substitutions import PathJoinSubstitution
from launch_ros.descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml

from arena_robots.caps import MobileSpec, stringify_float_matrix
from arena_robots.Sensor import SensorSpec, SensorType
from arena_robots.sensor_geometry import SensorGeometry

_TYPE_TO_NAV2: dict[str, str] = {
    SensorType.LASERSCAN.value: "LaserScan",
    SensorType.POINTCLOUD.value: "PointCloud2",
}

# Fallback raytrace/obstacle range when the mobile cap carries no laser block
_DEFAULT_LIDAR_RANGE = 10.0

CLEARANCE_MARGIN = 0.25  # m
FALLBACK_LINEAR_VEL = 0.5  # m/s
FALLBACK_ANGULAR_VEL = 1.5  # rad/s
MPPI_TIME_STEPS = 56
MPPI_MIN_PRUNE_DISTANCE = 1.7  # m
MPPI_VX_STD = 0.2  # m/s
COSTMAP_EDGE_MARGIN = 0.5  # m
DWB_SIM_TIME = 1.2  # s
DWB_FORWARD_POINT_DISTANCE = 0.1  # m
DWB_MIN_FORWARD_PRUNE_DISTANCE = 2.0  # m
SHIM_PLAN_AGE = 1.0  # s
SHIM_MIN_SAMPLING_DISTANCE = 0.5  # m
PURSUIT_MIN_LOOKAHEAD = 0.6  # m
PURSUIT_LOOKAHEAD_TIME = 1.2  # s
PURSUIT_MIN_SLOWDOWN_RADIUS = 0.9  # m
PURSUIT_SLOWDOWN_RADIUS_TIME = 1.8  # s

_CLEARING_SUFFIX = "_clearing"
_VOLUMETRIC_MAX_OBSTACLE_HEIGHT = 0.8
_STVL_X_FORWARD_FRUSTUM = 1
_STVL_FULL_TURN = 6.29


def compile_sensors_to_nav2(
    sensors: list[SensorSpec],
    *,
    max_range: float,
    obstacle_range_margin: float = 1.0,
    max_obstacle_height: float = 2.0,
    pointcloud_min_obstacle_height: float = 0.1,
    pointcloud_max_obstacle_height: float = _VOLUMETRIC_MAX_OBSTACLE_HEIGHT,
    laserscan_min_obstacle_height: float = 0.05,
    clearing: bool = True,
    marking: bool = True,
    inf_is_valid: bool = True,
    extra_per_source: dict[str, typing.Any] | None = None,
) -> dict[str, dict[str, typing.Any]]:
    """Compile SensorSpec entries with a nav2 costmap data_type into nav2's observation_sources_dict shape.

    `max_range` drives `raytrace_max_range` (clearing) so the costmap tracks the full
    sensor range rather than nav2's 3.0 m default. `obstacle_max_range` sits a margin
    below it: Isaac's 3D lidar emits phantom max-range points for missed rays, and a
    margin keeps those from leaking into the costmap as concentric arcs that no later
    raytrace ever clears. `inf_is_valid` lets no-return beams clear out to `max_range`.
    `pointcloud_min_obstacle_height` is a height floor for 3D cloud sources, so their
    ground returns are dropped instead of marked, and `pointcloud_max_obstacle_height` caps
    them below any ceiling. `laserscan_min_obstacle_height` is a
    lower floor for 2D scans: level returns always sit at beam height, so it only drops
    the ground strikes swept by a momentarily tilted robot (spawn bounce, door sills).
    `extra_per_source` is merged onto every emitted source last, letting callers layer
    layer-specific tunables (e.g. `observation_persistence` for the global costmap).
    """
    obstacle_max_range = max(0.0, max_range - obstacle_range_margin)
    out: dict[str, dict[str, typing.Any]] = {}
    for spec in sensors:
        type_str = spec.type.value if isinstance(spec.type, SensorType) else str(spec.type)
        data_type = _TYPE_TO_NAV2.get(type_str)
        if data_type is None:
            continue
        source: dict[str, typing.Any] = {
            "topic": spec.topic,
            "data_type": data_type,
            "max_obstacle_height": max_obstacle_height,
            "clearing": clearing,
            "marking": marking,
            "obstacle_max_range": obstacle_max_range,
            "raytrace_max_range": max_range,
            "inf_is_valid": inf_is_valid,
        }
        if data_type == "PointCloud2":
            source["min_obstacle_height"] = pointcloud_min_obstacle_height
            source["max_obstacle_height"] = pointcloud_max_obstacle_height
        elif data_type == "LaserScan":
            source["min_obstacle_height"] = laserscan_min_obstacle_height
        if extra_per_source:
            source.update(extra_per_source)
        out[spec.name] = source
    return out


def _type_str(spec: SensorSpec) -> str:
    return spec.type.value if isinstance(spec.type, SensorType) else str(spec.type)


def split_planar_sensors(
    sensors: list[SensorSpec],
    geometry: typing.Mapping[str, SensorGeometry],
) -> tuple[list[SensorSpec], list[SensorSpec]]:
    """One (planar, volumetric) costmap spec per backing sensor: its scan when planar, else its cloud."""
    groups: dict[str, dict[str, SensorSpec]] = {}
    for spec in sensors:
        type_str = _type_str(spec)
        if type_str in _TYPE_TO_NAV2:
            groups.setdefault(spec.sensor or spec.name, {})[type_str] = spec
    planar: list[SensorSpec] = []
    volumetric: list[SensorSpec] = []
    for backing, by_type in groups.items():
        scan = by_type.get(SensorType.LASERSCAN.value)
        cloud = by_type.get(SensorType.POINTCLOUD.value)
        shape = geometry.get(backing)
        is_planar = shape.planar if shape is not None else cloud is None
        if is_planar:
            planar.append(scan or next(iter(by_type.values())))
        else:
            volumetric.append(cloud or next(iter(by_type.values())))
    return planar, volumetric


def _clearing_frustum(geometry: SensorGeometry) -> tuple[float, float] | None:
    """(vertical, horizontal) full angles of an x-forward frustum inside the sensor's view."""
    horizontal = geometry.horizontal_fov
    if geometry.kind == "camera":
        vertical_half = math.atan(math.tan(geometry.vertical_max) * math.cos(horizontal / 2.0))
    else:
        vertical_half = min(-geometry.vertical_min, geometry.vertical_max)
    if vertical_half <= 0.0:
        return None
    if horizontal >= 2.0 * math.pi - 1e-3:
        horizontal = _STVL_FULL_TURN
    return 2.0 * vertical_half, horizontal


def compile_sensors_to_stvl(
    sensors: list[SensorSpec],
    geometry: typing.Mapping[str, SensorGeometry],
    *,
    default_range: float,
    obstacle_range_margin: float = 1.0,
    max_obstacle_height: float = _VOLUMETRIC_MAX_OBSTACLE_HEIGHT,
    min_obstacle_height: float = 0.1,
    decay_acceleration: float = 5.0,
    frame_prefix: str = "",
) -> dict[str, dict[str, typing.Any]]:
    """Compile volumetric specs into voxel-layer marking sources plus `<name>_clearing` frustums inside each sensor's view, a camera's posed in its body frame."""
    out: dict[str, dict[str, typing.Any]] = {}
    for spec in sensors:
        data_type = _TYPE_TO_NAV2[_type_str(spec)]
        shape = geometry.get(spec.sensor or spec.name)
        max_range = shape.max_range if shape is not None else default_range
        out[spec.name] = {
            "topic": spec.topic,
            "data_type": data_type,
            "marking": True,
            "clearing": False,
            "obstacle_range": max(0.0, max_range - obstacle_range_margin),
            "min_obstacle_height": min_obstacle_height,
            "max_obstacle_height": max_obstacle_height,
            "clear_after_reading": True,
        }
        frustum = _clearing_frustum(shape) if shape is not None else None
        if shape is None or frustum is None:
            continue
        vertical, horizontal = frustum
        clearing = out[f"{spec.name}{_CLEARING_SUFFIX}"] = {
            "topic": spec.topic,
            "data_type": data_type,
            "marking": False,
            "clearing": True,
            "model_type": _STVL_X_FORWARD_FRUSTUM,
            "min_z": shape.min_range,
            "max_z": max_range,
            "vertical_fov_angle": vertical,
            "horizontal_fov_angle": horizontal,
            "decay_acceleration": decay_acceleration,
        }
        if shape.kind == "camera" and spec.frame:
            clearing["sensor_frame"] = f"{frame_prefix}{spec.frame}"
    return out


def compile_sensors_to_collision_monitor(
    sensors: list[SensorSpec],
    geometry: typing.Mapping[str, SensorGeometry],
    *,
    pointcloud_min_height: float = 0.1,
    pointcloud_max_height: float = 2.0,
    min_range_margin: float = 0.01,
) -> dict[str, dict[str, typing.Any]]:
    """Compile SensorSpec entries into collision_monitor source shape.

    Unlike costmap observation sources (`data_type: LaserScan|PointCloud2`), collision
    monitor sources declare `type: scan|pointcloud` and fall back to scan when the key
    is missing, silently subscribing pointcloud topics with the wrong message type.
    """
    out: dict[str, dict[str, typing.Any]] = {}
    for spec in sensors:
        type_str = spec.type.value if isinstance(spec.type, SensorType) else str(spec.type)
        if type_str == SensorType.LASERSCAN.value:
            out[spec.name] = {"type": "scan", "topic": spec.topic}
        elif type_str == SensorType.POINTCLOUD.value:
            source: dict[str, typing.Any] = {
                "type": "pointcloud",
                "topic": spec.topic,
                "min_height": pointcloud_min_height,
                "max_height": pointcloud_max_height,
            }
            shape = geometry.get(spec.sensor or spec.name)
            if shape is not None and shape.min_range > 0.0:
                source["min_range"] = shape.min_range + min_range_margin
            out[spec.name] = source
    return out


def _load_mobile(path_str: str) -> MobileSpec:
    with open(path_str) as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"{path_str}: mobile cap file must be a mapping at top level")
    return MobileSpec(path=Path(path_str), raw=data, laser_block=lambda: data.get('laser'))


class SensorsDerivedYAML(YAMLFileSubstitution):
    """Emit `observation_sources{,_string,_string_planar,_string_global,_dict,_dict_planar,_dict_global}`
    and `collision_sources{,_dict}` from sensors+laser range.

    Local uses the full lidar range, with planar sensors under the `_planar` keys and
    volumetric ones under the bare keys. Global uses shorter capped ranges and pulls per-source
    overrides (`raytrace_max_range`, `obstacle_max_range`, `observation_persistence`) from
    the optional `nav2.global_observation` block in the mobile section of caps.yaml, which also sets the cloud
    sources' `min_obstacle_height` and `max_obstacle_height`. The voxel layer takes both heights
    from the optional `nav2.local_observation` block.
    """

    _GLOBAL_DEFAULT_RAYTRACE = 6.0
    _GLOBAL_DEFAULT_OBSTACLE = 5.0
    _GLOBAL_DEFAULT_PERSISTENCE = 0.0
    _GLOBAL_DEFAULT_MIN_HEIGHT = 0.1

    def __init__(
        self,
        mobile_path: launch.SomeSubstitutionsType,
        sensors_json: launch.SomeSubstitutionsType,
        frame_prefix: launch.SomeSubstitutionsType = '',
    ):
        super().__init__(path=[], default={}, substitute=False)
        self._mobile_path = launch.utilities.normalize_to_list_of_substitutions(mobile_path)
        self._sensors_json = launch.utilities.normalize_to_list_of_substitutions(sensors_json)
        self._frame_prefix = launch.utilities.normalize_to_list_of_substitutions(frame_prefix)

    def perform(self, context: launch.LaunchContext) -> str:
        mobile_str = launch.utilities.perform_substitutions(context, self._mobile_path)
        mobile = _load_mobile(mobile_str)
        max_range = mobile.laser.range if mobile.laser is not None else _DEFAULT_LIDAR_RANGE

        entries = json.loads(launch.utilities.perform_substitutions(context, self._sensors_json))
        sensors = [SensorSpec(name=d['name'], type=d['type'], topic=d['topic'], frame=d.get('frame', ''), sensor=d.get('sensor')) for d in entries]
        geometry = {d['sensor']: SensorGeometry(**d['geometry']) for d in entries if d.get('geometry')}

        planar, volumetric = split_planar_sensors(sensors, geometry)
        planar_sources = compile_sensors_to_nav2(planar, max_range=max_range)
        frame_prefix = launch.utilities.perform_substitutions(context, self._frame_prefix)
        local = mobile.raw.get('nav2', {}).get('local_observation', {}) or {}
        local_heights = {key: float(local[key]) for key in ('min_obstacle_height', 'max_obstacle_height') if key in local}
        l_include = local.get('include')
        included = None if l_include is None else set(l_include)
        unknown = set() if included is None else included - {s.name for s in volumetric}
        if unknown:
            raise ValueError(f"{mobile_str}: nav2.local_observation.include names no volumetric sensor: {sorted(unknown)}, volumetric sensors: {sorted(s.name for s in volumetric)}")
        local_volumetric = volumetric if included is None else [s for s in volumetric if s.name in included]
        local_sources = compile_sensors_to_stvl(local_volumetric, geometry, default_range=max_range, frame_prefix=frame_prefix, **local_heights)

        overrides = mobile.raw.get('nav2', {}).get('global_observation', {}) or {}
        g_raytrace = float(overrides.get('raytrace_max_range', min(max_range, self._GLOBAL_DEFAULT_RAYTRACE)))
        g_obstacle = float(overrides.get('obstacle_max_range', min(g_raytrace, self._GLOBAL_DEFAULT_OBSTACLE)))
        g_persistence = float(overrides.get('observation_persistence', self._GLOBAL_DEFAULT_PERSISTENCE))
        g_min_height = float(overrides.get('min_obstacle_height', self._GLOBAL_DEFAULT_MIN_HEIGHT))
        g_max_height = float(overrides.get('max_obstacle_height', _VOLUMETRIC_MAX_OBSTACLE_HEIGHT))
        g_include = overrides.get('include')
        if g_include is not None:
            include_names = set(g_include)
            global_sensors = [s for s in sensors if s.name in include_names]
        else:
            g_exclude = {str(t) for t in overrides.get('exclude_types', ())}
            global_sensors = [s for s in sensors if (s.type.value if isinstance(s.type, SensorType) else str(s.type)) not in g_exclude]
        global_sources = compile_sensors_to_nav2(
            global_sensors,
            max_range=g_raytrace,
            obstacle_range_margin=max(0.0, g_raytrace - g_obstacle),
            pointcloud_min_obstacle_height=g_min_height,
            pointcloud_max_obstacle_height=g_max_height,
            extra_per_source={'observation_persistence': g_persistence},
        )

        collision_sources = compile_sensors_to_collision_monitor(sensors, geometry)

        derived = {
            **({} if mobile.laser is None else {'slam_range': max_range}),
            'observation_sources_string': ' '.join(local_sources.keys()),
            'observation_sources_string_planar': ' '.join(planar_sources.keys()),
            'observation_sources_string_global': ' '.join(global_sources.keys()),
            'observation_sources': [*planar_sources.keys(), *local_sources.keys()],
            'observation_sources_dict': local_sources,
            'observation_sources_dict_planar': planar_sources,
            'observation_sources_dict_global': global_sources,
            'collision_sources': list(collision_sources.keys()),
            'collision_sources_dict': collision_sources,
        }
        tmp = tempfile.NamedTemporaryFile(mode='w', delete=False, suffix='.yaml')
        yaml.dump(derived, tmp)
        tmp.close()
        return tmp.name


class Nav2SubBlockYAML(YAMLFileSubstitution):
    """Extract the `nav2:` sub-block from the mobile section of caps.yaml and emit it at top level
    as a temp YAML file. Lets YAMLMergeSubstitution treat adapter-specific config
    (global_observation) as flat merge-time keys while they
    stay nested in the authored file."""

    def __init__(self, mobile_path: launch.SomeSubstitutionsType):
        super().__init__(path=[], default={}, substitute=False)
        self._path = launch.utilities.normalize_to_list_of_substitutions(mobile_path)

    def perform(self, context: launch.LaunchContext) -> str:
        path_str = launch.utilities.perform_substitutions(context, self._path)
        raw = _load_mobile(path_str).sub('nav2')
        tmp = tempfile.NamedTemporaryFile(mode='w', delete=False, suffix='.yaml')
        yaml.dump(raw, tmp)
        tmp.close()
        return tmp.name


def motion_model(mobile: MobileSpec) -> str:
    """MPPI motion model of a mobile base: Omni, Ackermann or DiffDrive."""
    if mobile.is_holonomic:
        return 'Omni'
    return 'Ackermann' if mobile.min_turning_radius > 0.0 else 'DiffDrive'


def _top_speed(mobile: MobileSpec) -> float:
    vel = mobile.velocity_limits
    if vel is None:
        return 0.0
    return max(abs(bound) for axis in (vel.linear, vel.lateral) if axis is not None for bound in (axis.min, axis.max))


def dwb_speed_params(mobile: MobileSpec) -> dict[str, typing.Any]:
    """Path length DWB scores against, long enough for a rollout at the base's top speed."""
    return {'dwb_forward_prune_distance': max(DWB_MIN_FORWARD_PRUNE_DISTANCE, _top_speed(mobile) * DWB_SIM_TIME + DWB_FORWARD_POINT_DISTANCE)}


def shim_speed_params(mobile: MobileSpec) -> dict[str, typing.Any]:
    """Distance from the plan start to the heading point of the rotation shim, ahead of a base that drives on at top speed while the plan arrives."""
    return {'shim_sampling_distance': max(SHIM_MIN_SAMPLING_DISTANCE, _top_speed(mobile) * SHIM_PLAN_AGE)}


def pursuit_speed_params(mobile: MobileSpec) -> dict[str, typing.Any]:
    """Lookahead of pure pursuit and the curve radius below which it slows down, both growing with the speed of the base."""
    speed = _top_speed(mobile)
    return {
        'pursuit_min_lookahead': PURSUIT_MIN_LOOKAHEAD,
        'pursuit_max_lookahead': max(PURSUIT_MIN_LOOKAHEAD, speed * PURSUIT_LOOKAHEAD_TIME),
        'pursuit_lookahead_time': PURSUIT_LOOKAHEAD_TIME,
        'pursuit_slowdown_radius': max(PURSUIT_MIN_SLOWDOWN_RADIUS, speed * PURSUIT_SLOWDOWN_RADIUS_TIME),
    }


def mppi_speed_params(mobile: MobileSpec, nav2_params: dict[str, typing.Any]) -> dict[str, typing.Any]:
    """MPPI horizon, path length and speed sampling that reach the base's top speed inside the local costmap, empty for a base without one."""
    speed = _top_speed(mobile)
    if speed <= 0.0:
        return {}
    period = 1.0 / float(nav2_params['controller_server']['ros__parameters']['controller_frequency'])
    costmap = nav2_params['local_costmap']['local_costmap']['ros__parameters']
    reach = min(float(costmap['width']), float(costmap['height'])) / 2.0 - COSTMAP_EDGE_MARGIN
    steps = max(1, min(MPPI_TIME_STEPS, math.floor(reach / (speed * period) + 1e-9)))
    return {
        'mppi_time_steps': steps,
        'mppi_prune_distance': max(MPPI_MIN_PRUNE_DISTANCE, speed * steps * period),
        'mppi_v_std': MPPI_VX_STD * math.sqrt(max(1.0, speed)),
    }


class Nav2KinematicsDerivedYAML(YAMLFileSubstitution):
    """Emit controller-agnostic velocity/acceleration keys from the top-level
    ``velocity_limits``/``acceleration_limits`` in the mobile section of caps.yaml, the
    ``motion_model`` of the base, the ``turning_radius`` of a car-like one, the keys of `dwb_speed_params`,
    `shim_speed_params` and `pursuit_speed_params` and, given the nav2 params, those of `mppi_speed_params`.

    These are the planner envelope (what nav2 may sample), not the hardware
    envelope (motor firmware / ``diff_drive_controller`` clip downstream).

    Controller plugin configs reference these via ``${max_linear_vel}`` etc.,
    letting each controller map the generic envelope onto its plugin-specific
    field names. Controllers wanting a lower cap can drop the ``${...}`` ref
    and hardcode the literal instead.
    """

    def __init__(self, mobile_path: launch.SomeSubstitutionsType, nav2_params: launch.SomeSubstitutionsType | None = None):
        super().__init__(path=[], default={}, substitute=False)
        self._path = launch.utilities.normalize_to_list_of_substitutions(mobile_path)
        self._nav2_params = None if nav2_params is None else launch.utilities.normalize_to_list_of_substitutions(nav2_params)

    def perform(self, context: launch.LaunchContext) -> str:
        path_str = launch.utilities.perform_substitutions(context, self._path)
        mobile = _load_mobile(path_str)

        out: dict[str, typing.Any] = {'motion_model': motion_model(mobile)}
        if mobile.min_turning_radius > 0.0:
            out['turning_radius'] = mobile.min_turning_radius
        out.update(dwb_speed_params(mobile))
        out.update(shim_speed_params(mobile))
        out.update(pursuit_speed_params(mobile))
        vel = mobile.velocity_limits
        if vel is None:
            launch.logging.get_logger('nav2').warning(f"{path_str} has no velocity_limits, the controllers plan at {FALLBACK_LINEAR_VEL} m/s")
            out.update(min_linear_vel=-FALLBACK_LINEAR_VEL, max_linear_vel=FALLBACK_LINEAR_VEL, min_angular_vel=-FALLBACK_ANGULAR_VEL, max_angular_vel=FALLBACK_ANGULAR_VEL)
        else:
            out['min_linear_vel'] = vel.linear.min
            out['max_linear_vel'] = vel.linear.max
            out['min_angular_vel'] = vel.angular.min
            out['max_angular_vel'] = vel.angular.max
            if vel.lateral is not None:
                out['min_lateral_vel'] = vel.lateral.min
                out['max_lateral_vel'] = vel.lateral.max

        if self._nav2_params is not None:
            with open(launch.utilities.perform_substitutions(context, self._nav2_params)) as f:
                out.update(mppi_speed_params(mobile, yaml.safe_load(f)))

        acc = mobile.acceleration_limits
        if acc is not None:
            out['linear_acc'] = acc.linear
            out['angular_acc'] = acc.angular
            out['linear_decel'] = -acc.linear
            out['angular_decel'] = -acc.angular
            lateral_acc = acc.lateral if acc.lateral is not None else (acc.linear if vel is not None and vel.lateral is not None else None)
            if lateral_acc is not None:
                out['lateral_acc'] = lateral_acc
                out['lateral_decel'] = -lateral_acc

        tmp = tempfile.NamedTemporaryFile(mode='w', delete=False, suffix='.yaml')
        yaml.dump(out if out else {}, tmp)
        tmp.close()
        return tmp.name


def _footprint_box(mobile: MobileSpec, margin: float) -> dict[str, typing.Any] | None:
    footprint = mobile.footprint
    if footprint:
        xs = [x for x, _ in footprint]
        ys = [y for _, y in footprint]
        x0, x1, y0, y1 = min(xs) - margin, max(xs) + margin, min(ys) - margin, max(ys) + margin
        return {'type': 'polygon', 'points': stringify_float_matrix([[x1, y1], [x1, y0], [x0, y0], [x0, y1]])}
    if mobile.radius is not None:
        return {'type': 'circle', 'radius': mobile.radius + margin}
    return None


def clearance_latency(sensors: list[dict[str, typing.Any]], nav2_params: dict[str, typing.Any]) -> float:
    """One scan period of the primary lidar plus one controller period, in seconds."""
    period = 1.0 / float(nav2_params['controller_server']['ros__parameters']['controller_frequency'])
    for kind in (SensorType.LASERSCAN.value, SensorType.POINTCLOUD.value):
        rates = [float(d['geometry'].get('update_rate', 0.0)) for d in sensors if d['type'] == kind and d.get('geometry')]
        rates = [rate for rate in rates if rate > 0.0]
        if rates:
            return period + 1.0 / rates[0]
    return period


def clearance_zone(mobile: MobileSpec, latency: float) -> tuple[dict[str, typing.Any], float] | None:
    """Footprint grown by CLEARANCE_MARGIN plus the braking distance down to the speed that stops within CLEARANCE_MARGIN after `latency`, and that speed, braking at `acceleration_limits` or else the base `limits`."""
    vel = mobile.velocity_limits
    acc = mobile.acceleration_limits
    limits = mobile.limits
    a = acc.linear if acc is not None else (math.inf if limits is None else limits.acceleration.get('linear', math.inf))
    if vel is None or not 0.0 < a < math.inf:
        return None
    cap = a * (math.sqrt(latency**2 + 2.0 * CLEARANCE_MARGIN / a) - latency)
    if cap >= vel.linear.max:
        return None
    shape = _footprint_box(mobile, CLEARANCE_MARGIN + (vel.linear.max**2 - cap**2) / (2.0 * a))
    if shape is None:
        return None
    return shape, cap


class Nav2CollisionDerivedYAML(YAMLFileSubstitution):
    """Compile top-level `footprint` and `polygons_dict` from the mobile section of caps.yaml
    into the stringified form nav2's collision_monitor expects, overriding any
    raw float lists emitted by the preceding YAMLFileSubstitution(mobile_path),
    and emit the costmaps' `inflation_radius` and, given the sensors and nav2 params, the clearance zone."""

    def __init__(
        self,
        mobile_path: launch.SomeSubstitutionsType,
        sensors_json: launch.SomeSubstitutionsType | None = None,
        nav2_params: launch.SomeSubstitutionsType | None = None,
    ):
        super().__init__(path=[], default={}, substitute=False)
        self._path = launch.utilities.normalize_to_list_of_substitutions(mobile_path)
        self._sensors_json = None if sensors_json is None else launch.utilities.normalize_to_list_of_substitutions(sensors_json)
        self._nav2_params = None if nav2_params is None else launch.utilities.normalize_to_list_of_substitutions(nav2_params)

    def perform(self, context: launch.LaunchContext) -> str:
        path_str = launch.utilities.perform_substitutions(context, self._path)
        mobile = _load_mobile(path_str)
        raw = mobile.raw

        out: dict[str, typing.Any] = {}

        footprint_raw = raw.get('footprint')
        if isinstance(footprint_raw, list):
            out['footprint'] = stringify_float_matrix([[float(c) for c in pt] for pt in footprint_raw])

        padding = mobile.footprint_padding
        if padding is not None:
            out['footprint_padding'] = padding

        inflation = mobile.inflation_radius
        if inflation is not None:
            out['inflation_radius'] = inflation

        polygons_raw = raw.get('polygons_dict')
        if isinstance(polygons_raw, dict) and polygons_raw:
            out['polygons'] = list(polygons_raw.keys())
            compiled: dict[str, typing.Any] = {}
            for name, entry in polygons_raw.items():
                ptype = entry.get('type')
                polygon_entry: dict[str, typing.Any] = {}
                for field in ('type', 'action_type', 'polygon_pub_topic', 'min_points', 'visualize', 'enabled', 'slowdown_ratio'):
                    if field in entry:
                        polygon_entry[field] = entry[field]
                if ptype == 'polygon':
                    pts = entry.get('points')
                    if isinstance(pts, list):
                        polygon_entry['points'] = stringify_float_matrix([[float(c) for c in pt] for pt in pts])
                    else:
                        polygon_entry['points'] = pts
                elif ptype == 'circle':
                    if 'radius' in entry:
                        polygon_entry['radius'] = entry['radius']
                compiled[name] = polygon_entry
            out['polygons_dict'] = compiled

        vel = mobile.velocity_limits
        if self._sensors_json is not None and self._nav2_params is not None and vel is not None:
            sensors = json.loads(launch.utilities.perform_substitutions(context, self._sensors_json))
            with open(launch.utilities.perform_substitutions(context, self._nav2_params)) as f:
                nav2_params = yaml.safe_load(f)
            zone = clearance_zone(mobile, clearance_latency(sensors, nav2_params))
            if zone is not None:
                shape, cap = zone
                out['clearance_zone'], out['clearance_speed_percentage'] = shape, 100.0 * cap / vel.linear.max
                limit = {
                    **shape,
                    'action_type': 'limit',
                    'linear_limit': cap,
                    'angular_limit': vel.angular.max,
                    'min_points': 3,
                    'visualize': True,
                    'polygon_pub_topic': 'polygon_limit',
                    'enabled': True,
                }
                out['polygons'] = [*out.get('polygons', ['StopPolygon']), 'ClearanceLimit']
                out['polygons_dict'] = {**out.get('polygons_dict', {}), 'ClearanceLimit': limit}

        tmp = tempfile.NamedTemporaryFile(mode='w', delete=False, suffix='.yaml')
        yaml.dump(out if out else {}, tmp)
        tmp.close()
        return tmp.name


def nav2_cfg(*parts: str | launch.Substitution) -> PathJoinSubstitution:
    """A path under `config/nav2`."""
    return PathJoinSubstitution([FindPackageShare('arena_robots'), 'config', 'nav2', *parts])


def _overlaid_nav2_yaml(params_overlay: str | launch.Substitution) -> YAMLMergeSubstitution:
    return YAMLMergeSubstitution(
        YAMLFileSubstitution(nav2_cfg('nav2.yaml')),
        YAMLDropSubstitution(YAMLFileSubstitution(params_overlay, default={}), 'substitutions'),
    )


def nav2_substitutions(
    *,
    namespace: str | launch.Substitution,
    frame: str | launch.Substitution,
    base_frame: str | launch.Substitution,
    arena_env_node: str | launch.Substitution,
    env_namespace: str | launch.Substitution,
    global_planner: str | launch.Substitution,
    local_planner: str | launch.Substitution,
    inter_planner: str | launch.Substitution,
    mapping: str | launch.Substitution,
    scan_topic: str | launch.Substitution,
    mobile_caps: str | launch.Substitution,
    sensors_json: str | launch.Substitution,
    params_overlay: str | launch.Substitution,
) -> YAMLMergeSubstitution:
    """The values of the `${...}` placeholders in the nav2 parameter files."""
    nav2_params = _overlaid_nav2_yaml(params_overlay)
    interplanner_cfg = nav2_cfg('interplanners', inter_planner, 'interplanner_config.yaml')
    interplanner_yaml = YAMLFileSubstitution(interplanner_cfg)

    def retrieve(key: str) -> YAMLRetrieveSubstitution:
        return YAMLRetrieveSubstitution(interplanner_yaml, key)

    return YAMLMergeSubstitution(
        YAMLFileSubstitution(nav2_cfg('defaults', 'model_params.yaml')),
        YAMLFileSubstitution(mobile_caps),
        Nav2SubBlockYAML(mobile_caps),
        Nav2CollisionDerivedYAML(mobile_caps, sensors_json, nav2_params),
        Nav2KinematicsDerivedYAML(mobile_caps, nav2_params),
        SensorsDerivedYAML(mobile_caps, sensors_json, frame),
        YAMLFileSubstitution(nav2_cfg('defaults', 'controller_config.yaml')),
        YAMLFileSubstitution(nav2_cfg('controllers', local_planner, 'controller_config.yaml')),
        YAMLFileSubstitution(nav2_cfg('defaults', 'planner_config.yaml')),
        YAMLFileSubstitution(nav2_cfg('planners', global_planner, 'planner_config.yaml')),
        YAMLFileSubstitution(nav2_cfg('defaults', 'interplanner_config.yaml')),
        YAMLFileSubstitution(interplanner_cfg),
        YAMLSelectSubstitution(YAMLFileSubstitution(params_overlay, default={}), 'substitutions'),
        YAMLFileSubstitution.from_dict(
            {
                'frame': frame,
                'base_frame': base_frame,
                'arena_env_node': arena_env_node,
                'env_namespace': env_namespace,
                'namespace': namespace,
                'map_topic': PythonExpression(['"', namespace, '/map" if "', mapping, '" == "slam" else "', arena_env_node, '/map"']),
                'scan_topic': scan_topic,
                'default_nav_to_pose_bt_xml': retrieve('bt_navigator/ros__parameters/default_nav_to_pose_bt_xml'),
                'default_nav_through_poses_bt_xml': retrieve('bt_navigator/ros__parameters/default_nav_through_poses_bt_xml'),
                'plugin_lib_names': retrieve('bt_navigator/ros__parameters/plugin_lib_names'),
            },
            substitute=True,
        ),
    )


def nav2_parameter_file(substitutions: launch.Substitution, *, namespace: str | launch.Substitution, use_sim_time: str | launch.Substitution, params_overlay: str | launch.Substitution) -> ParameterFile:
    """`nav2.yaml` with its overlay and placeholders filled in, rooted at the robot's namespace."""
    return ParameterFile(
        RewrittenYaml(
            source_file=YAMLReplaceSubstitution(obj=YAMLFileSubstitution(_overlaid_nav2_yaml(params_overlay)), substitutions=YAMLFileSubstitution(substitutions)),
            root_key=namespace,
            param_rewrites={'use_sim_time': use_sim_time},
            convert_types=True,
        ),
        allow_substs=True,
    )
