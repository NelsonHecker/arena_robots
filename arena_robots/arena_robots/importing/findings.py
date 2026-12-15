"""Findings on an imported robot: attribution, licenses, references, the files its kind needs and the installed copy."""

from __future__ import annotations

import filecmp
import typing
from collections.abc import Iterator
from pathlib import Path

import yaml

from arena_robots.importing import fetch
from arena_robots.importing.attribution import FILE, MESHES_DIR, UPSTREAM_DIR, imported, load_all, meshes_path, sha256
from arena_robots.importing.references import TEXT_SUFFIXES, dynamic_packages, references

_COMMON = ("model_params.yaml", "caps.yaml", "control.yaml", "assembly.yaml", "urdf/{name}.urdf.xacro")
_LEGGED = (*_COMMON, "urdf/base_hw/{name}.ros2_control.urdf", "launch/bringup.launch.py")
REQUIRED: dict[str, tuple[str, ...]] = {
    "wheeled": _COMMON,
    "quadruped": (*_LEGGED, "champ/gait.yaml"),
    "humanoid": _COMMON,
    "arm": _COMMON,
    "gripper": _COMMON,
}
POLICIES = "config/policies"
_MEASURED = ("mobile", "power")
BUILD = "system_build(packages=['arena_robots'])"


class Finding(typing.NamedTuple):
    check: str
    severity: typing.Literal["error", "warning"]
    message: str
    fix: str


def _attribution(robot: Path) -> Iterator[Finding]:
    covered: set[str] = set()
    for path, attribution in load_all(robot).items():
        for source in attribution.sources:
            where = f"{source.package or source.path} of {source.url}"
            if source.verdict in ("no", "unclear"):
                yield Finding("import.license", "error", f"{path.name}: the license of {where} is {source.license}, verdict {source.verdict}", "ask the user, a robot without a clear license that allows redistribution cannot land")
            elif source.verdict == "nc":
                yield Finding("import.license", "warning", f"{path.name}: {where} is under {source.license}, non-commercial use only", "tell the user before the robot lands")
            for name, entry in source.files.items():
                covered.add(name)
                file = robot / name
                if not file.is_file():
                    yield Finding("import.attribution", "error", f"{name} of {where} is missing", "robots_fetch with the same arguments")
                elif not entry.modified and sha256(file.read_bytes()) != entry.sha256:
                    yield Finding("import.attribution", "error", f"{name} differs from the fetched file and is not marked modified", "robots_write the change, it marks the file")
        for reference in attribution.unresolved:
            yield Finding("import.reference", "warning", f"not found in the source: {reference}", "drop the reference with robots_write, or fetch from a source that has the file")
    if not (robot / MESHES_DIR / ".git").exists():
        for top in (UPSTREAM_DIR, MESHES_DIR):
            for file in sorted((robot / top).rglob("*")):
                name = file.relative_to(robot).as_posix()
                if file.is_file() and name not in covered and file.name != FILE and not file.name.startswith("LICENSE."):
                    yield Finding("import.attribution", "error", f"{name} has no attribution", "bring it in through robots_fetch")


def _references(robot: Path) -> Iterator[Finding]:
    for file in sorted((robot / "urdf").rglob("*")):
        if not file.is_file() or file.suffix.lower() not in TEXT_SUFFIXES:
            continue
        text = file.read_text(encoding="utf-8", errors="replace")
        name = file.relative_to(robot).as_posix()
        for reference in references(text):
            if reference.package not in (None, "arena_robots") and not fetch.installed(reference.package):
                yield Finding("import.reference", "error", f"{name} refers to {reference}, a package this workspace lacks", f"fetch the description that holds {reference.package}, or drop the reference with robots_write")
        for dynamic in dynamic_packages(text):
            yield Finding("import.reference", "error", f"{name} builds a package name from an expression: {dynamic}", "robots_write it with the package spelled out")


def _kind(robot: Path, kind: str) -> Iterator[Finding]:
    for pattern in REQUIRED[kind]:
        path = pattern.format(name=robot.name)
        if not (robot / path).is_file():
            yield Finding("import.kind", "error", f"a {kind} robot needs {path}", f"robots_guide(kind='{kind}') says what it holds, robots_write writes it")
    if kind == "humanoid" and not any((robot / POLICIES).glob("*.yaml")):
        yield Finding("import.kind", "warning", f"no walking policy in {POLICIES}, the robot moves in flatsim only", "robots_guide(kind='humanoid'), section on policies")


def _sources(robot: Path) -> Iterator[Finding]:
    try:
        caps = yaml.safe_load((robot / "caps.yaml").read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError):
        return
    for section in _MEASURED:
        values = caps.get(section) if isinstance(caps, dict) else None
        if isinstance(values, dict) and not values.get("source"):
            yield Finding("import.source", "warning", f"caps.yaml {section} names no source, its values count as guessed", f"add {section}.source, the URL of the data sheet its values come from")


def gazebo(urdf: str) -> list[Finding]:
    """Findings on the Gazebo plugins Arena reads an instance through."""
    from arena_robots import urdf_facts
    from arena_robots.Sensor import plugin_bridge_rows

    found = []
    if not any(ros_topic == "pose" for _, ros_topic, _, _ in plugin_bridge_rows(urdf, "")):
        found.append("gz-sim-pose-publisher-system with publish_model_pose, the robot has no odometry transform in Gazebo")
    if not urdf_facts.model_plugins(urdf, "libgz_ros2_control-system.so"):
        found.append("libgz_ros2_control-system.so, the controllers do not start in Gazebo")
    return [Finding("import.gazebo", "error", f"the URDF lacks the plugin {plugin}", "add it to the wrapper, robots_guide shows the block") for plugin in found]


def _shaping(robot: Path) -> list[str]:
    """Files that shape the robot in a simulator, attribution, license texts and docs aside."""
    names = sorted(path.relative_to(robot).as_posix() for path in robot.rglob("*") if path.is_file() and not {".git", "__pycache__"} & set(path.relative_to(robot).parts))
    return [name for name in names if not Path(name).name.startswith(("ATTRIBUTION", "LICENSE", "README"))]


def _install(robot: Path, installed: Path) -> Iterator[Finding]:
    stale = [name for name in _shaping(robot) if not _same(robot / name, installed / name)]
    if stale:
        yield Finding("import.install", "error", f"the installed robot lacks {len(stale)} file(s) of the checkout, among them {stale[0]}", BUILD)


def _same(file: Path, other: Path) -> bool:
    return other.is_file() and filecmp.cmp(file, other)


def findings(robot: Path, installed: Path) -> list[Finding]:
    """Findings on ``robot``, a robot directory of the checkout, none for a robot that was not imported."""
    if not imported(robot):
        return []
    kind = load_all(robot)[robot / FILE].kind
    return [*_attribution(robot), *_references(robot), *_kind(robot, kind), *_sources(robot), *_install(robot, installed)]


def digest(robot: Path) -> str:
    """Hash of the files that shape the robot in a simulator."""
    shaping = _shaping(robot)
    if (robot / MESHES_DIR / ".git").exists() and (path := meshes_path(robot)) is not None:
        meshes = load_all(robot)[path].files
        shaping = [name for name in shaping if not name.startswith(f"{MESHES_DIR}/") or name in meshes]
    return sha256("".join(f"{name} {sha256((robot / name).read_bytes())}\n" for name in shaping).encode())
