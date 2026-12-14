"""Unroll of an imported robot: the files that land with it and the git commands that land it."""

from __future__ import annotations

import os
import shlex
import shutil
import typing
from pathlib import Path

import attrs

from arena_robots.importing import RobotImportError
from arena_robots.importing.attribution import LOCAL_URL, MESHES_DIR, MESHES_FILE, Attribution, meshes_path

ORG = "arena-robots"
PACKAGE = Path("arena_robots")
GOLDEN = PACKAGE / "tests" / "golden"


@attrs.frozen
class Command:
    """One command of the unroll, ``outward`` when it leaves this machine."""

    run: str
    outward: bool = False


class Unrolled(typing.NamedTuple):
    meshes: str
    reason: str
    written: list[str]
    commands: list[Command]


def _sh(*args: object) -> str:
    return shlex.join(str(arg) for arg in args)


def _upstream_blocker(meshes: Attribution) -> str | None:
    """Why the meshes cannot be a submodule of their source repo, None when they can."""
    if any(source.url == LOCAL_URL or source.url.startswith("file:") or source.commit is None for source in meshes.sources):
        return "the meshes come from a local source"
    if len({(source.url, source.commit) for source in meshes.sources}) > 1:
        return "the meshes come from more than one repo"
    if any(entry.modified or entry.sha256 != entry.upstream_sha256 for entry in meshes.files.values()):
        return "a mesh file was modified"
    return None


def _sparse(meshes: Attribution) -> list[str]:
    """The directories of the source repo that hold the fetched meshes, one per package."""
    return sorted({os.path.commonpath([os.path.dirname(entry.upstream) for entry in source.files.values()]) for source in meshes.sources} - {""})


def _submodule(sdk: Path, rel: str, name: str, url: str, extra: dict[str, str]) -> list[Command]:
    key = f"submodule.{rel}"
    branch = extra.pop("branch", None)
    settings = {"update": "none", "robot": name, **extra}
    return [
        Command(_sh("git", "-C", sdk, "submodule", "add", "--name", rel, *(["-b", branch] if branch else []), url, rel)),
        *(Command(_sh("git", "-C", sdk, "config", "-f", ".gitmodules", f"{key}.{option}", value)) for option, value in settings.items()),
    ]


def unroll(arena: Path, robot: Path, golden: str | None, choice: typing.Literal["auto", "upstream", "mirror"]) -> Unrolled:
    """Write the golden URDF, place the mesh attribution, and list the commands that land ``robot``."""
    sdk = arena / "arena_robots"
    name = robot.name
    rel = f"{(PACKAGE / 'robots' / name / MESHES_DIR).as_posix()}"
    path = meshes_path(robot)
    meshes = Attribution.load(path) if path is not None else None
    if (robot / MESHES_DIR / ".git").exists():
        raise RobotImportError(f"the meshes of {name!r} are a repo already", "the rest of the commands of the earlier unroll applies")
    written: list[str] = []
    mode, reason = "none", "the robot has no mesh files"
    commands = [Command(_sh("git", "-C", sdk, "switch", "-c", f"feature/{name}"))]
    if meshes is not None:
        blocker = _upstream_blocker(meshes)
        if choice == "upstream" and blocker is not None:
            raise RobotImportError(f"meshes=upstream does not fit: {blocker}", "pass meshes=mirror")
        mode = "mirror" if choice == "mirror" or blocker is not None else "upstream"
        reason = "asked for" if choice != "auto" else blocker or "all meshes come unchanged from one public repo"
        if mode == "upstream":
            commands += _upstream(sdk, robot, rel, meshes, written)
        else:
            commands += _mirror(sdk, robot, rel)
            for stale in (robot / MESHES_FILE, *robot.glob("LICENSE.meshes.*")):
                stale.unlink(missing_ok=True)
    if golden is not None:
        file = sdk / GOLDEN / f"{name}_default.urdf"
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_text(golden, encoding="utf-8")
        written.append(str(file))
    paths = [(PACKAGE / "robots" / name).as_posix(), *([".gitmodules"] if meshes is not None else []), *([(GOLDEN / f"{name}_default.urdf").as_posix()] if golden is not None else [])]
    commands += [
        Command(_sh("git", "-C", sdk, "add", *paths)),
        Command(_sh("git", "-C", sdk, "commit", "-m", f"feature: add {name}")),
        Command(_sh("git", "-C", sdk, "push", "-u", "origin", f"feature/{name}"), outward=True),
        Command(_sh("git", "-C", arena, "switch", "-c", f"feature/{name}")),
        Command(_sh("git", "-C", arena, "add", "arena_robots")),
        Command(_sh("git", "-C", arena, "commit", "-m", f"arena_robots: add {name}")),
        Command(_sh("git", "-C", arena, "push", "-u", "origin", f"feature/{name}"), outward=True),
    ]
    return Unrolled(mode, reason, written, commands)


def _upstream(sdk: Path, robot: Path, rel: str, meshes: Attribution, written: list[str]) -> list[Command]:
    """Meshes as a sparse submodule of the source repo at the fetched commit."""
    attribution = attrs.evolve(meshes, sources=[attrs.evolve(source, license_file=source.license_file and source.license_file.replace("LICENSE.", "LICENSE.meshes.", 1)) for source in meshes.sources])
    for before, after in zip(meshes.sources, attribution.sources, strict=True):
        if before.license_file is not None and after.license_file is not None and (robot / MESHES_DIR / before.license_file).is_file():
            shutil.copyfile(robot / MESHES_DIR / before.license_file, robot / after.license_file)
            written.append(str(robot / after.license_file))
    if not (robot / MESHES_FILE).is_file():
        attribution.save(robot / MESHES_FILE)
    written.append(str(robot / MESHES_FILE))
    source = meshes.sources[0]
    sparse = _sparse(meshes)
    return [
        Command(_sh("rm", "-r", robot / MESHES_DIR)),
        *_submodule(sdk, rel, robot.name, source.url, {**({"branch": source.branch} if source.branch else {}), **({"sparse": " ".join(sparse)} if sparse else {})}),
        Command(_sh("git", "-C", robot / MESHES_DIR, "checkout", "--detach", source.commit)),
        *([Command(_sh("git", "-C", robot / MESHES_DIR, "sparse-checkout", "set", *sparse))] if sparse else []),
    ]


def _mirror(sdk: Path, robot: Path, rel: str) -> list[Command]:
    """Meshes as an own repo under the robots organization."""
    meshes = robot / MESHES_DIR
    url = f"https://github.com/{ORG}/{robot.name}.git"
    return [
        Command(_sh("git", "-C", meshes, "init", "-b", "main")),
        Command(_sh("git", "-C", meshes, "add", "-A")),
        Command(_sh("git", "-C", meshes, "commit", "-m", f"import {robot.name} meshes")),
        Command(_sh("git", "-C", meshes, "remote", "add", "origin", url)),
        Command(_sh("gh", "repo", "create", f"{ORG}/{robot.name}", "--public", "--description", f"{robot.name} meshes"), outward=True),
        Command(_sh("git", "-C", meshes, "push", "-u", "origin", "main"), outward=True),
        *_submodule(sdk, rel, robot.name, url, {}),
        Command(_sh("git", "-C", sdk, "submodule", "absorbgitdirs", rel)),
    ]
