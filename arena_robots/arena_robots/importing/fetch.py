"""Fetch of a robot description from a git repo or a local path into a robot directory."""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import tempfile
import typing
from collections.abc import Callable, Iterable
from pathlib import Path
from urllib.parse import urlsplit

import attrs

from arena_robots.importing import RobotImportError
from arena_robots.importing import license as licenses
from arena_robots.importing.attribution import FILE, KINDS, LOCAL_URL, MESHES_DIR, UPSTREAM_DIR, Attribution, FileEntry, Source, imported, load_all, sha256
from arena_robots.importing.references import MESH_SUFFIXES, TEXT_SUFFIXES, Reference, dynamic_packages, rewrite, side_files

NAME = re.compile(r"[A-Za-z][A-Za-z0-9_]*")
_URL = re.compile(r"(?:[a-z][a-z0-9+.-]*://|[\w.-]+@[\w.-]+:)\S+")
_COMMIT = re.compile(r"[0-9a-f]{40}")
_LFS = b"version https://git-lfs"
_GIT_TIMEOUT_S = 900.0


def git(*args: str, cwd: Path | None = None, local: bool = False) -> str:
    """Output of one git command that never prompts and runs no hooks, repos of this machine in reach only with ``local``."""
    env = {**os.environ, "GIT_TERMINAL_PROMPT": "0", "GIT_ALLOW_PROTOCOL": "https:http:ssh:git" + (":file" if local else "")}
    try:
        done = subprocess.run(["git", "-c", "core.hooksPath=/dev/null", *args], cwd=cwd, env=env, capture_output=True, text=True, stdin=subprocess.DEVNULL, timeout=_GIT_TIMEOUT_S)
    except subprocess.TimeoutExpired as exc:
        raise RobotImportError(f"git {args[0]} did not finish within {_GIT_TIMEOUT_S:.0f} s") from exc
    if done.returncode:
        raise RobotImportError(f"git {args[0]} failed: {done.stderr.strip().splitlines()[-1] if done.stderr.strip() else f'exit code {done.returncode}'}")
    return done.stdout


@attrs.frozen
class Origin:
    """The repo a checked out tree came from, its commit None for a plain local directory."""

    root: Path
    url: str
    ref: str | None = None
    branch: str | None = None
    commit: str | None = None

    @property
    def local(self) -> bool:
        return self.url.startswith("file:")


def clone(url: str, ref: str | None, into: Path) -> Origin:
    """Check out one commit of ``url``: a branch, a tag, a full commit sha, or the default branch."""
    if url.startswith("-") or (ref or "").startswith("-"):
        raise RobotImportError("source and ref cannot start with '-'")
    parts = urlsplit(url)
    if parts.password is not None or (parts.scheme in ("http", "https") and parts.username is not None):
        raise RobotImportError("the source URL carries credentials, which the attribution would keep", "pass the URL without them, git reads credentials from its credential helper")
    local = parts.scheme == "file"
    git("init", "-q", str(into))
    git("remote", "add", "origin", url, cwd=into)
    branch = None
    if ref is None:
        head = next((line.split()[1] for line in git("ls-remote", "--symref", "origin", "HEAD", cwd=into, local=local).splitlines() if line.startswith("ref: ")), None)
        branch = head.removeprefix("refs/heads/") if head else None
    elif not _COMMIT.fullmatch(ref) and git("ls-remote", "--heads", "origin", f"refs/heads/{ref}", cwd=into, local=local).strip():
        branch = ref
    git("fetch", "-q", "--depth", "1", "origin", ref or "HEAD", cwd=into, local=local)
    git("checkout", "-q", "FETCH_HEAD", cwd=into)
    return Origin(into, url, ref or branch, branch, git("rev-parse", "HEAD", cwd=into).strip())


class _Tree:
    """The checked out source: its packages, submodules and the origin of each file."""

    def __init__(self, origin: Origin) -> None:
        self.origin = origin
        self.root = origin.root.resolve()
        self._submodules: list[Origin] | None = None
        self._index()

    def _index(self) -> None:
        self.manifests: dict[Path, licenses.Package] = {}
        for path in sorted(self.root.rglob("package.xml")):
            if licenses.within(path, self.root) and (manifest := licenses.read_package(path)) is not None:
                self.manifests[path.parent] = manifest

    def _fetch_submodules(self) -> bool:
        """Check the submodules out, False when there is nothing new."""
        if self._submodules is not None or self.origin.commit is None or not (self.root / ".gitmodules").is_file():
            return False
        git("submodule", "update", "-q", "--init", "--recursive", "--depth", "1", cwd=self.root, local=self.origin.local)
        self._submodules = []
        for line in git("submodule", "foreach", "-q", "--recursive", "echo $displaypath", cwd=self.root).splitlines():
            path = self.root / line
            self._submodules.append(Origin(path, git("remote", "get-url", "origin", cwd=path).strip(), commit=git("rev-parse", "HEAD", cwd=path).strip()))
        self._index()
        return True

    def package(self, name: str) -> Path | None:
        """Directory of a package of this source, by manifest name, else by directory name."""
        for _ in range(2):
            found = next((path for path, manifest in self.manifests.items() if manifest.name == name), None)
            found = found or next((path for path in sorted(self.root.rglob(name)) if path.is_dir() and ".git" not in path.parts), None)
            if found is not None or not self._fetch_submodules():
                return found
        return None

    def origin_of(self, path: Path) -> Origin:
        inside = [origin for origin in self._submodules or [] if path.is_relative_to(origin.root)]
        return max(inside, key=lambda origin: len(origin.root.parts), default=attrs.evolve(self.origin, root=self.root))

    def manifest_of(self, path: Path) -> tuple[Path, licenses.Package | None]:
        origin = self.origin_of(path)
        for directory in path.parents:
            if directory in self.manifests:
                return directory, self.manifests[directory]
            if directory == origin.root:
                break
        return origin.root, None

    def relative(self, path: Path) -> str:
        return path.relative_to(self.root).as_posix()

    def inside(self, path: Path) -> bool:
        return licenses.within(path, self.root)


def _is_mesh(path: Path) -> bool:
    return path.suffix.lower() in MESH_SUFFIXES


def installed(package: str) -> bool:
    """Whether a package outside the source is installed in this workspace."""
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix

    try:
        get_package_prefix(package)
    except (PackageNotFoundError, ValueError):
        return False
    return True


class _Collector:
    """Walks the references of a description from its entry file and renders every file as Arena keeps it."""

    def __init__(self, name: str, tree: _Tree) -> None:
        self.name = name
        self.tree = tree
        self.upstream: dict[Path, bytes] = {}
        self.written: dict[Path, bytes] = {}
        self.unresolved: dict[str, None] = {}
        self.external: dict[str, None] = {}

    def target(self, path: Path) -> str:
        """Path of a source file in the robot directory."""
        return f"{MESHES_DIR if _is_mesh(path) else UPSTREAM_DIR}/{self.tree.relative(path)}"

    def collect(self, entry: Path) -> None:
        queue = [entry]
        while queue:
            path = queue.pop()
            if path in self.upstream:
                continue
            data = path.read_bytes()
            if data.startswith(_LFS):
                raise RobotImportError(f"{self.tree.relative(path)} is a Git LFS pointer, not the file", "install git-lfs where the tools run, then fetch again")
            self.upstream[path] = data
            if _is_mesh(path):
                self.written[path] = data
                queue += self._side_files(path, data)
            elif path.suffix.lower() in TEXT_SUFFIXES:
                found: list[Path] = []
                text = data.decode(errors="replace")
                self.written[path] = rewrite(text, lambda reference, path=path, found=found: self._resolve(reference, path, found)).encode()
                for reference in dynamic_packages(text):
                    self._miss(path, reference)
                queue += found
            else:
                self.written[path] = data

    def _miss(self, holder: Path, reference: object) -> None:
        self.unresolved[f"{self.tree.relative(holder)}: {reference}"] = None

    def _side_files(self, path: Path, data: bytes) -> list[Path]:
        found = []
        for name in side_files(path.suffix, data):
            file = path.parent / name
            if file.is_file() and self.tree.inside(file):
                found.append(file.resolve())
            else:
                self._miss(path, name)
        return found

    def _resolve(self, reference: Reference, holder: Path, found: list[Path]) -> str | None:
        """Arena's form of a reference, its files added to ``found``."""
        base = holder.parent
        if reference.package is not None:
            package = self.tree.package(reference.package)
            if package is None:
                if installed(reference.package):
                    self.external[reference.package] = None
                else:
                    self._miss(holder, reference)
                return None
            base = package
        prefix = os.path.normpath(base / reference.path)
        matches = self._matches(base, reference)
        if not matches or not Path(prefix).is_relative_to(self.tree.root):
            self._miss(holder, reference)
            return None
        files, directory = matches
        meshes = [path for path in files if _is_mesh(path)]
        as_mesh = len(meshes) == len(files) or (directory and bool(meshes) and not reference.find)
        chosen = meshes if as_mesh else [path for path in files if not _is_mesh(path)]
        if len(chosen) != len(files):
            self._miss(holder, f"{reference} names meshes and other files at once, only the {'meshes' if as_mesh else 'other files'} were taken")
        found += chosen
        relative = Path(prefix).relative_to(self.tree.root).as_posix()
        root = f"robots/{self.name}/{MESHES_DIR if as_mesh else UPSTREAM_DIR}"
        tail = "" if relative == "." else f"/{relative}"
        return f"package://arena_robots/{root}{tail}" if as_mesh else f"$(find arena_robots)/{root}{tail}"

    def _matches(self, base: Path, reference: Reference) -> tuple[list[Path], bool] | None:
        """Files a reference can name, and whether it names a directory."""
        pattern = reference.pattern
        if "*" in pattern:
            paths = [path for path in base.glob(pattern) if path.is_file()]
        else:
            paths = [base / pattern]
        directory = len(paths) == 1 and paths[0].is_dir()
        if directory:
            paths = [path for path in sorted(paths[0].rglob("*")) if path.suffix.lower() in MESH_SUFFIXES | TEXT_SUFFIXES]
        files = [path.resolve() for path in paths if path.is_file() and self.tree.inside(path)]
        return (files, directory) if files else None


def _sources(collector: _Collector, paths: Iterable[Path], stated: str | None) -> tuple[list[Source], dict[str, bytes]]:
    """Attribution sources of ``paths``, with the license texts by file name in the robot or mesh directory."""
    tree = collector.tree
    sources: dict[tuple[Path, Path | None], Source] = {}
    texts: dict[str, bytes] = {}
    for path in sorted(paths):
        origin = tree.origin_of(path)
        directory, manifest = tree.manifest_of(path)
        license_path = licenses.nearest_file(path, origin.root)
        key = (directory, license_path)
        if key not in sources:
            data = license_path.read_bytes() if license_path is not None else None
            if stated is not None:
                spdx = licenses.identify_name(stated)
                name, verdict = (stated, licenses.verdict_of(spdx))
            else:
                name, verdict = licenses.resolve(data.decode(errors="replace") if data is not None else None, manifest.licenses if manifest is not None else ())
            stem = manifest.name if manifest is not None else directory.name if origin.commit is None or directory != origin.root else Path(origin.url).stem
            file = None
            if data is not None:
                file = next(candidate for index in range(len(sources) + 1) if texts.get(candidate := f"LICENSE.{stem}{f'.{index}' if index else ''}", data) == data)
                texts[file] = data
            sources[key] = Source(
                url=origin.url,
                ref=origin.ref,
                branch=origin.branch,
                commit=origin.commit,
                package=manifest.name if manifest is not None else None,
                path=directory.relative_to(origin.root).as_posix(),
                license=name,
                verdict=verdict.value,
                license_file=file,
                authors=list(manifest.authors) if manifest is not None else [],
            )
        sources[key].files[collector.target(path)] = FileEntry(upstream=path.relative_to(origin.root).as_posix(), upstream_sha256=sha256(collector.upstream[path]), sha256=sha256(collector.written[path]))
    return list(sources.values()), texts


class Fetched(typing.NamedTuple):
    path: Path
    description: Attribution
    meshes: Attribution | None
    external: list[str]


def _checkout(source: str, ref: str | None, stated: str | None, scratch: Path) -> tuple[Origin, Path | None]:
    """The source tree, with the entry file when ``source`` is a single local file."""
    if _URL.fullmatch(source):
        if stated is not None:
            raise RobotImportError("license is read from a git source, not passed", "license is for a local file or directory only")
        return clone(source, ref, scratch / "source"), None
    local = Path(source).expanduser()
    if not local.exists():
        raise RobotImportError(f"{source!r} is neither a git URL nor a path on the server", "a git URL has a scheme, such as https://github.com/<owner>/<repo>.git")
    if (local / ".git").exists():
        return _checkout(local.resolve().as_uri(), ref, stated, scratch)
    if stated is None or licenses.identify_name(stated) == licenses.UNKNOWN:
        raise RobotImportError("a local source needs its license", "pass license as an SPDX identifier such as BSD-3-Clause, ask the user when it is not known")
    local = local.resolve()
    return (Origin(local, LOCAL_URL), None) if local.is_dir() else (Origin(local.parent, LOCAL_URL), local)


def fetch(robots: Path, name: str, source: str, path: str | None, kind: str, *, ref: str | None = None, stated_license: str | None = None, overwrite: bool = False) -> Fetched:
    """Bring the description at ``path`` of ``source`` with everything it references into ``robots/<name>``."""
    if not NAME.fullmatch(name):
        raise RobotImportError(f"{name!r} is no robot name", "letters, digits and underscores, starting with a letter")
    if kind not in KINDS:
        raise RobotImportError(f"unknown kind {kind!r}", f"kinds: {', '.join(KINDS)}")
    robot = robots / name
    if robot.exists() and not imported(robot):
        raise RobotImportError(f"{name!r} exists and was not imported", "pick another name")
    with tempfile.TemporaryDirectory(prefix="robots-fetch-") as scratch:
        origin, entry = _checkout(source, ref, stated_license, Path(scratch))
        tree = _Tree(origin)
        if entry is None:
            if not path:
                raise RobotImportError("pass path, the URDF or xacro inside the source", f"candidates: {', '.join(_candidates(tree)) or 'none'}")
            entry = tree.root / path
        if not entry.is_file() or not tree.inside(entry):
            raise RobotImportError(f"no file {path!r} in the source", f"candidates: {', '.join(_candidates(tree)) or 'none'}")
        entry = entry.resolve()
        collector = _Collector(name, tree)
        collector.collect(entry)
        mesh_paths = [item for item in collector.upstream if _is_mesh(item)]
        sources, texts = _sources(collector, [item for item in collector.upstream if not _is_mesh(item)], stated_license)
        description = Attribution(kind=kind, entry=collector.target(entry), sources=sources, unresolved=list(collector.unresolved))
        files = {collector.target(item): data for item, data in collector.written.items()} | texts
        meshes = None
        if mesh_paths:
            sources, texts = _sources(collector, mesh_paths, stated_license)
            meshes = Attribution(kind=kind, entry=MESHES_DIR, sources=sources)
            files |= {f"{MESHES_DIR}/{file}": data for file, data in texts.items()}
        _install(robot, files, overwrite)
        description.save(robot / FILE)
        if meshes is not None:
            meshes.save(robot / MESHES_DIR / FILE)
    return Fetched(robot, description, meshes, list(collector.external))


def _candidates(tree: _Tree) -> list[str]:
    paths = [path for path in sorted(tree.root.rglob("*")) if ".git" not in path.parts and (path.suffix == ".urdf" or path.name.endswith(".urdf.xacro"))]
    return [tree.relative(path) for path in paths[:40]]


def _install(robot: Path, files: dict[str, bytes], overwrite: bool) -> None:
    """Write the fetched files, dropping those an earlier fetch left behind."""
    if (robot / MESHES_DIR / ".git").exists():
        raise RobotImportError(f"the meshes of {robot.name!r} are a submodule", "fetch under another name, or work in the submodule")
    previous = {path: entry for attribution in load_all(robot).values() for path, entry in attribution.files.items()} if imported(robot) else {}
    changed = [path for path, entry in previous.items() if entry.modified or ((robot / path).is_file() and sha256((robot / path).read_bytes()) != entry.sha256)]
    if changed and not overwrite:
        raise RobotImportError(f"changed after the last fetch: {', '.join(changed)}", "pass overwrite=true to lose those changes")
    for path in previous:
        (robot / path).unlink(missing_ok=True)
    for path, data in files.items():
        target = robot / path
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
    for top in (UPSTREAM_DIR, MESHES_DIR):
        for directory in sorted((path for path in (robot / top).rglob("*") if path.is_dir()), reverse=True):
            if not any(directory.iterdir()):
                shutil.rmtree(directory)


def write(robot: Path, path: str, change: Callable[[str | None], str]) -> bool:
    """Write one text file of an imported robot, True when it was a fetched file and is now marked modified."""
    if not imported(robot):
        raise RobotImportError(f"{robot.name!r} was not imported", "robots_fetch brings a robot in, other robots are edited in the checkout")
    target = (robot / path).resolve()
    if not target.is_relative_to(robot.resolve()) or target == robot.resolve() or ".git" in Path(path).parts:
        raise RobotImportError(f"{path!r} is outside the robot directory")
    if target.name.startswith(("ATTRIBUTION", "LICENSE")):
        raise RobotImportError(f"{target.name} is written by robots_fetch only")
    key = target.relative_to(robot.resolve()).as_posix()
    text = change(target.read_text(encoding="utf-8") if target.is_file() else None)
    attributions = load_all(robot)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(text, encoding="utf-8")
    for file, attribution in attributions.items():
        entry = attribution.files.get(key)
        if entry is not None:
            entry.sha256 = sha256(text.encode())
            entry.modified = entry.sha256 != entry.upstream_sha256
            attribution.save(file)
            return True
    return False
