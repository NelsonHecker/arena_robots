"""The attribution files of an imported robot, one for its description and one for its meshes."""

from __future__ import annotations

import hashlib
from pathlib import Path

import attrs
import yaml

FILE = "ATTRIBUTION.yaml"
MESHES_FILE = "ATTRIBUTION.meshes.yaml"
"""Mesh attribution in the robot directory, where the meshes are a submodule of their source repo."""

MESHES_DIR = "meshes"
UPSTREAM_DIR = "urdf/upstream"
LOCAL_URL = "local"
KINDS = ("wheeled", "quadruped", "humanoid", "arm", "gripper")


def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


@attrs.define
class FileEntry:
    """One fetched file, keyed by its path in the robot directory."""

    upstream: str
    upstream_sha256: str
    sha256: str
    modified: bool = False


@attrs.define
class Source:
    """The files taken from one package of one repo under one license."""

    url: str
    ref: str | None
    branch: str | None
    commit: str | None
    package: str | None
    path: str
    license: str
    verdict: str
    license_file: str | None
    authors: list[str]
    files: dict[str, FileEntry] = attrs.field(factory=dict)


@attrs.define
class Attribution:
    """Sources of the description or the meshes of one robot."""

    kind: str
    entry: str
    sources: list[Source] = attrs.field(factory=list)
    unresolved: list[str] = attrs.field(factory=list)

    @property
    def files(self) -> dict[str, FileEntry]:
        return {path: entry for source in self.sources for path, entry in source.files.items()}

    def save(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(yaml.safe_dump(attrs.asdict(self), sort_keys=False, width=1000), encoding="utf-8")

    @classmethod
    def load(cls, path: Path) -> Attribution:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        sources = [Source(**{**source, "files": {name: FileEntry(**entry) for name, entry in source["files"].items()}}) for source in data.pop("sources")]
        return cls(**data, sources=sources)


def imported(robot: Path) -> bool:
    return (robot / FILE).is_file()


def meshes_path(robot: Path) -> Path | None:
    """The mesh attribution of a robot directory, ``None`` for a robot without fetched meshes."""
    return next((path for path in (robot / MESHES_DIR / FILE, robot / MESHES_FILE) if path.is_file()), None)


def load_all(robot: Path) -> dict[Path, Attribution]:
    """Every attribution file of an imported robot with its content."""
    paths = [robot / FILE, *([path] if (path := meshes_path(robot)) is not None else [])]
    return {path: Attribution.load(path) for path in paths}
