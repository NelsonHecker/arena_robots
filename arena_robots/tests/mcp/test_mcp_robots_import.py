from __future__ import annotations

import asyncio
import shlex
import shutil
import socket
import subprocess
import time
from collections.abc import Iterator
from pathlib import Path

import pytest
import yaml

pytest.importorskip("arena_mcp")

from arena_mcp.core import ToolError
from arena_robots import mcp
from arena_robots.importing import RobotImportError, verdicts
from arena_robots.importing.attribution import FILE, MESHES_FILE, Attribution, sha256
from arena_robots.importing.fetch import fetch
from arena_robots.importing.findings import digest, findings, gazebo
from arena_robots.importing.unroll import Command, unroll

MIT = "MIT License\n\nPermission is hereby granted, free of charge, to any person obtaining a copy\n"
BSD = "Redistribution and use in source and binary forms, with or without modification, are permitted.\nNeither the name of the holder may be used to endorse or promote products.\n"
URDF = """<robot name="cart" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <!-- $(find cart_description)/urdf/gone.xacro -->
  <xacro:include filename="parts/wheel.xacro"/>
  <xacro:include filename="$(find grip_description)/urdf/grip.xacro"/>
  <link name="base_link"><visual><geometry><mesh filename="package://cart_description/meshes/base.obj"/></geometry></visual></link>
  <link name="lid"><visual><geometry><mesh filename="../meshes/${side}_lid.stl"/></geometry></visual></link>
</robot>
"""
WHEEL = '<robot xmlns:xacro="http://www.ros.org/wiki/xacro"><link name="w"><visual><geometry><mesh filename="file://$(find cart_description)/meshes/wheel.stl"/></geometry></visual></link></robot>\n'
GRIP = '<robot xmlns:xacro="http://www.ros.org/wiki/xacro"><link name="g"><visual><geometry><mesh filename="package://grip_description/meshes/grip.stl"/></geometry></visual></link></robot>\n'


def _git(cwd: Path, *args: str) -> str:
    identity = ["-c", "user.name=t", "-c", "user.email=t@t", "-c", "protocol.file.allow=always"]
    return subprocess.run(["git", *identity, *args], cwd=cwd, check=True, capture_output=True, text=True).stdout.strip()


def _write(root: Path, files: dict[str, str | bytes]) -> None:
    for name, data in files.items():
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data if isinstance(data, bytes) else data.encode())


def _manifest(name: str, license: str) -> str:
    return f"<package format='3'><name>{name}</name><license>{license}</license><author>Ada</author></package>"


@pytest.fixture
def upstream(tmp_path: Path) -> Path:
    """A git repo with two description packages under different licenses."""
    repo = tmp_path / "upstream"
    _write(
        repo,
        {
            "LICENSE": MIT,
            "cart_description/package.xml": _manifest("cart_description", "MIT"),
            "cart_description/urdf/cart.urdf.xacro": URDF,
            "cart_description/urdf/parts/wheel.xacro": WHEEL,
            "cart_description/meshes/base.obj": "mtllib base.mtl\n",
            "cart_description/meshes/base.mtl": "newmtl a\nmap_Kd paint.png\n",
            "cart_description/meshes/paint.png": b"\x89PNG",
            "cart_description/meshes/wheel.stl": b"solid wheel",
            "cart_description/meshes/left_lid.stl": b"solid left",
            "cart_description/meshes/right_lid.stl": b"solid right",
            "cart_description/meshes/unused.stl": b"solid unused",
            "tools/grip_description/LICENSE": BSD,
            "tools/grip_description/package.xml": _manifest("grip_description", "BSD"),
            "tools/grip_description/urdf/grip.xacro": GRIP,
            "tools/grip_description/meshes/grip.stl": b"solid grip",
        },
    )
    _git(repo, "init", "-q", "-b", "main")
    _git(repo, "add", "-A")
    _git(repo, "commit", "-qm", "cart")
    return repo


@pytest.fixture
def robots(tmp_path: Path) -> Path:
    path = tmp_path / "robots"
    path.mkdir()
    return path


ENTRY = "cart_description/urdf/cart.urdf.xacro"


def test_fetch_follows_every_reference_and_rewrites_it(upstream: Path, robots: Path) -> None:
    done = fetch(robots, "cart", upstream.as_uri(), ENTRY, "wheeled")
    robot = robots / "cart"
    assert set(done.description.files) == {f"urdf/upstream/{ENTRY}", "urdf/upstream/cart_description/urdf/parts/wheel.xacro", "urdf/upstream/tools/grip_description/urdf/grip.xacro"}
    assert done.meshes is not None
    meshes = {name.removeprefix("meshes/") for name in done.meshes.files}
    assert meshes == {f"cart_description/meshes/{name}" for name in ("base.obj", "base.mtl", "paint.png", "wheel.stl", "left_lid.stl", "right_lid.stl")} | {"tools/grip_description/meshes/grip.stl"}
    text = (robot / done.description.entry).read_text()
    assert "<!-- $(find cart_description)/urdf/gone.xacro -->" in text
    assert '"$(find arena_robots)/robots/cart/urdf/upstream/cart_description/urdf/parts/wheel.xacro"' in text
    assert '"package://arena_robots/robots/cart/meshes/cart_description/meshes/${side}_lid.stl"' in text
    assert done.description.unresolved == []


def test_fetch_attributes_each_package_at_its_commit_and_license(upstream: Path, robots: Path) -> None:
    fetch(robots, "cart", upstream.as_uri(), ENTRY, "wheeled")
    description = Attribution.load(robots / "cart" / FILE)
    meshes = Attribution.load(robots / "cart" / "meshes" / FILE)
    commit = _git(upstream, "rev-parse", "HEAD")
    for attribution, root in ((description, robots / "cart"), (meshes, robots / "cart" / "meshes")):
        assert {(source.package, source.license, source.verdict, source.commit, source.branch) for source in attribution.sources} == {
            ("cart_description", "MIT", "yes", commit, "main"),
            ("grip_description", "BSD-3-Clause", "yes", commit, "main"),
        }
        assert {(root / str(source.license_file)).read_text() for source in attribution.sources} == {MIT, BSD}
        for name, entry in attribution.files.items():
            assert entry.upstream_sha256 == sha256((upstream / entry.upstream).read_bytes())
            assert entry.sha256 == sha256((robots / "cart" / name).read_bytes())


def test_license_that_contradicts_the_manifest_is_unclear(upstream: Path, robots: Path) -> None:
    _write(upstream, {"tools/grip_description/package.xml": _manifest("grip_description", "GPLv3")})
    _git(upstream, "commit", "-qam", "relicense")
    done = fetch(robots, "cart", upstream.as_uri(), ENTRY, "wheeled")
    assert {source.package: source.verdict for source in done.description.sources} == {"cart_description": "yes", "grip_description": "unclear"}
    errors = [finding for finding in findings(robots / "cart", robots / "cart") if finding.check == "import.license"]
    assert errors and all(finding.severity == "error" and "GPLv3" in finding.message for finding in errors)


def test_a_missing_reference_is_kept_and_found(upstream: Path, robots: Path) -> None:
    (upstream / ENTRY).write_text(URDF.replace("grip_description)", "no_such_description)"))
    _git(upstream, "commit", "-qam", "break")
    done = fetch(robots, "cart", upstream.as_uri(), ENTRY, "wheeled")
    assert done.description.unresolved == [f"{ENTRY}: $(find no_such_description)/urdf/grip.xacro"]
    assert any(finding.check == "import.reference" and finding.severity == "error" and "no_such_description" in finding.message for finding in findings(robots / "cart", robots / "cart"))


def test_a_local_urdf_needs_its_license(upstream: Path, robots: Path, tmp_path: Path) -> None:
    local = tmp_path / "handed" / "cart.urdf"
    _write(local.parent, {"cart.urdf": "<robot name='cart'><link name='base_link'/></robot>"})
    with pytest.raises(RobotImportError, match="needs its license"):
        fetch(robots, "cart", str(local), None, "wheeled")
    done = fetch(robots, "cart", str(local), None, "wheeled", stated_license="BSD-3-Clause")
    assert [(source.url, source.commit, source.license, source.verdict) for source in done.description.sources] == [("local", None, "BSD-3-Clause", "yes")]
    with pytest.raises(RobotImportError, match="read from a git source"):
        fetch(robots, "other", upstream.as_uri(), ENTRY, "wheeled", stated_license="MIT")


def test_fetch_refuses_a_path_that_leaves_the_source(upstream: Path, robots: Path, tmp_path: Path) -> None:
    (tmp_path / "secret.urdf").write_text("<robot name='x'/>")
    with pytest.raises(RobotImportError, match="no file"):
        fetch(robots, "cart", upstream.as_uri(), "../secret.urdf", "wheeled")
    (upstream / "link.urdf").symlink_to(tmp_path / "secret.urdf")
    _git(upstream, "add", "-A")
    _git(upstream, "commit", "-qm", "link")
    with pytest.raises(RobotImportError, match="no file"):
        fetch(robots, "cart", upstream.as_uri(), "link.urdf", "wheeled")


@pytest.fixture
def served(tmp_path: Path) -> Iterator[str]:
    """URL of a git server on this machine that serves the repos under tmp_path."""
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    server = subprocess.Popen(["git", "daemon", "--export-all", f"--base-path={tmp_path}", "--listen=127.0.0.1", f"--port={port}"])
    try:
        for _ in range(100):
            with socket.socket() as probe:
                if probe.connect_ex(("127.0.0.1", port)) == 0:
                    break
            time.sleep(0.1)
        yield f"git://127.0.0.1:{port}"
    finally:
        server.terminate()
        server.wait()


def test_a_remote_source_cannot_reach_a_repo_of_this_machine(upstream: Path, robots: Path, tmp_path: Path, served: str) -> None:
    private = tmp_path / "private"
    _write(private, {"package.xml": _manifest("arm_description", "MIT"), "meshes/arm.stl": b"solid private"})
    _git(private, "init", "-q", "-b", "main")
    _git(private, "add", "-A")
    _git(private, "commit", "-qm", "private")
    _git(upstream, "submodule", "add", "-q", private.as_uri(), "arm")
    (upstream / ENTRY).write_text(URDF.replace("package://cart_description/meshes/base.obj", "package://arm_description/meshes/arm.stl"))
    _git(upstream, "commit", "-qam", "reach out")
    with pytest.raises(RobotImportError, match="submodule failed"):
        fetch(robots, "cart", f"{served}/upstream", ENTRY, "wheeled")
    assert not (robots / "cart").exists()
    done = fetch(robots, "cart", upstream.as_uri(), ENTRY, "wheeled")
    assert done.meshes is not None
    assert {source.package: (source.url, source.commit) for source in done.meshes.sources}["arm_description"] == (private.as_uri(), _git(private, "rev-parse", "HEAD"))


@pytest.mark.parametrize("url", ["https://s3cret@example.org/cart.git", "https://ada:s3cret@example.org/cart.git", "ssh://ada:s3cret@example.org/cart.git"])
def test_a_source_url_with_credentials_is_refused_without_repeating_it(url: str, robots: Path) -> None:
    with pytest.raises(RobotImportError, match="carries credentials") as refused:
        fetch(robots, "cart", url, ENTRY, "wheeled")
    assert "s3cret" not in f"{refused.value} {refused.value.hint}"
    assert not (robots / "cart").exists()


def test_a_remote_source_is_fetched_at_its_commit(upstream: Path, robots: Path, served: str) -> None:
    done = fetch(robots, "cart", f"{served}/upstream", ENTRY, "wheeled", ref="main")
    assert {(source.url, source.commit) for source in done.description.sources} == {(f"{served}/upstream", _git(upstream, "rev-parse", "HEAD"))}


def test_links_that_leave_the_source_are_not_followed(upstream: Path, robots: Path, tmp_path: Path) -> None:
    secret = tmp_path / "secret"
    secret.write_text("TOP SECRET")
    manifest = tmp_path / "package.xml"
    manifest.write_text(_manifest("secret_description", "Secret License"))
    for name, target in {"LICENSE": secret, "tools/grip_description/LICENSE": secret, "tools/grip_description/package.xml": manifest, "cart_description/meshes/wheel.stl": Path("../../.git/config")}.items():
        (upstream / name).unlink()
        (upstream / name).symlink_to(target)
    _git(upstream, "commit", "-qam", "link out")
    done = fetch(robots, "cart", upstream.as_uri(), ENTRY, "wheeled")
    texts = [file.read_bytes() for file in (robots / "cart").rglob("*") if file.is_file()]
    assert not any(needle in text for text in texts for needle in (b"TOP SECRET", b"Secret License", b"repositoryformatversion"))
    assert not [file for file in (robots / "cart").rglob("LICENSE*")]
    assert {source.package: (source.license, source.verdict, source.license_file) for source in done.description.sources}["cart_description"] == ("MIT", "yes", None)
    assert any("wheel.stl" in reference for reference in done.description.unresolved)


@pytest.fixture
def cart(upstream: Path, robots: Path, monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> Path:
    """A fetched cart inside a checkout the tools take for their own."""
    arena = tmp_path / "arena"
    target = arena / "arena_robots" / "arena_robots"
    target.mkdir(parents=True)
    robots.rename(target / "robots")
    monkeypatch.setenv("ARENA_DIR", str(arena))
    fetch(target / "robots", "cart", upstream.as_uri(), ENTRY, "wheeled")
    return target / "robots" / "cart"


def test_write_marks_a_changed_upstream_file(cart: Path) -> None:
    entry = f"urdf/upstream/{ENTRY}"
    assert mcp.robots_write("cart", entry, edits=[('name="lid"', 'name="cover"')])["marked_modified"]
    assert Attribution.load(cart / FILE).files[entry].modified
    assert not [finding for finding in findings(cart, cart) if finding.check == "import.attribution"]
    assert not mcp.robots_write("cart", "caps.yaml", "mobile: {}\n")["marked_modified"]
    assert mcp.robots_files("cart", "caps.yaml")["content"] == "mobile: {}\n"
    with pytest.raises(ToolError, match="instead of once"):
        mcp.robots_write("cart", entry, edits=[("no such text", "x")])
    with pytest.raises(ToolError, match="does not parse"):
        mcp.robots_write("cart", "caps.yaml", "mobile: {")
    for path, reason in ((FILE, "robots_fetch only"), ("../other.yaml", "outside")):
        with pytest.raises(ToolError, match=reason):
            mcp.robots_write("cart", path, "a: 1\n")


def test_findings_name_the_changed_the_uncovered_and_the_missing_files(cart: Path) -> None:
    wheel = cart / "meshes/cart_description/meshes/wheel.stl"
    wheel.write_bytes(b"solid other")
    (cart / "meshes/extra.stl").write_bytes(b"solid extra")
    found = findings(cart, cart.parent / "not_installed")
    messages = {(finding.check, finding.message.split()[0]) for finding in found}
    assert ("import.attribution", "meshes/cart_description/meshes/wheel.stl") in messages
    assert ("import.attribution", "meshes/extra.stl") in messages
    assert any(finding.check == "import.kind" and "control.yaml" in finding.message for finding in found)
    assert any(finding.check == "import.install" and "system_build" in finding.fix for finding in found)


def test_a_robot_without_the_gazebo_plugins_is_an_error() -> None:
    assert [finding.check for finding in gazebo("<robot name='cart'><link name='base_link'/></robot>")] == ["import.gazebo"] * 2
    assert gazebo(mcp._view("jackal").effective_caps({}).rendered_urdf()) == []


def test_the_wrapper_of_the_guide_carries_the_gazebo_plugins() -> None:
    wrapper = mcp.robots_guide("wheeled")["guide"].split("```xml\n")[1].split("```")[0]
    assert gazebo(wrapper) == []


def test_only_files_that_shape_the_robot_need_a_build(cart: Path, tmp_path: Path) -> None:
    installed = tmp_path / "installed"
    shutil.copytree(cart, installed)
    (cart / MESHES_FILE).write_text((cart / "meshes" / FILE).read_text())
    assert not [finding for finding in findings(cart, installed) if finding.check == "import.install"]
    (cart / "caps.yaml").write_text("mobile: {}\n")
    assert [finding.check for finding in findings(cart, installed) if finding.check == "import.install"]


def test_a_quadruped_misses_its_gait(upstream: Path, robots: Path) -> None:
    fetch(robots, "dog", upstream.as_uri(), ENTRY, "quadruped")
    assert any(finding.check == "import.kind" and "champ/gait.yaml" in finding.message for finding in findings(robots / "dog", robots / "dog"))


def test_measured_caps_without_a_source_are_a_warning(cart: Path) -> None:
    (cart / "caps.yaml").write_text("mobile: {odom_frame: odom}\npower: {source: 'https://example.org/sheet.pdf'}\n")
    assert [finding.message.split()[1] for finding in findings(cart, cart) if finding.check == "import.source"] == ["mobile"]


def test_fetching_again_keeps_local_changes_unless_told(cart: Path, upstream: Path) -> None:
    entry = f"urdf/upstream/{ENTRY}"
    mcp.robots_write("cart", entry, edits=[('name="lid"', 'name="cover"')])
    with pytest.raises(RobotImportError, match="changed after the last fetch"):
        fetch(cart.parent, "cart", upstream.as_uri(), ENTRY, "wheeled")
    fetch(cart.parent, "cart", upstream.as_uri(), ENTRY, "wheeled", overwrite=True)
    assert 'name="lid"' in (cart / entry).read_text()


@pytest.mark.parametrize("kind", ["wheeled", "quadruped", "humanoid", "arm", "gripper"])
def test_guide_serves_the_runbook_and_one_kind(kind: str) -> None:
    guide = mcp.robots_guide(kind)  # pyright: ignore[reportArgumentType]
    assert "## Runbook" in guide["guide"]
    assert [line for line in guide["guide"].splitlines() if line.startswith("## Kind")] == [f"## Kind: {kind}"]


LOG = """
benchmark: preflight verdict
contestant  stage           verdict  episodes  weak  worst_progress
default     preflight-cart  ok       2/2       0     97%
default     preflight-a1    weak     2/2       1     12%
"""


def test_a_verdict_counts_until_the_robot_changes(cart: Path, tmp_path: Path) -> None:
    rows = verdicts.parse(LOG)
    assert rows["cart"] == {"verdict": "ok", "episodes": "2/2", "worst_progress": "97%"} and rows["a1"]["verdict"] == "weak"
    verdicts.record(tmp_path, "cart", "mujoco", rows["cart"], digest(cart))
    assert verdicts.open_simulators(tmp_path, "cart", ["mujoco", "gazebo"], digest(cart)) == {"gazebo": "not run"}
    (cart / "caps.yaml").write_text("mobile: {odom_frame: odom}\n")
    assert verdicts.open_simulators(tmp_path, "cart", ["mujoco"], digest(cart)) == {"mujoco": "run on older files"}


def test_preflight_takes_one_sim_or_all(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    with pytest.raises(ToolError, match="not both"):
        asyncio.run(mcp.robots_preflight(["jackal"], sim="mujoco", all_sims=True))
    installed = tmp_path / ".installed"
    installed.write_text("docker\nevaluation\n")
    monkeypatch.setenv("INSTALLED", str(installed))
    with pytest.raises(ToolError, match="no simulator is installed"):
        asyncio.run(mcp.robots_preflight(["jackal"], all_sims=True))
    installed.write_text("docker\nflatsim\ngazebo\n")
    assert mcp._installed_sims() == ["gazebo", "flatsim"]


def test_a_walking_policy_runs_on_mujoco_physics_where_another_sim_shows_it() -> None:
    assert mcp._physics("g1", "gazebo") == mcp._physics("g1", "isaac") == ["sim.physics:=mujoco"]
    assert mcp._physics("g1", "flatsim") == mcp._physics("jackal", "gazebo") == []


def test_unroll_refuses_a_robot_with_errors_or_without_verdicts(cart: Path) -> None:
    with pytest.raises(ToolError, match="robots_check has"):
        mcp.robots_unroll("cart")
    with pytest.raises(ToolError, match="was not imported"):
        mcp.robots_unroll("jackal")


def _run(commands: list[Command], swap: dict[str, str]) -> None:
    for command in commands:
        if command.outward:
            continue
        line = command.run
        for old, new in swap.items():
            line = line.replace(old, new)
        argv = shlex.split(line)
        if argv[0] == "git":
            argv[1:1] = ["-c", "user.name=t", "-c", "user.email=t@t", "-c", "protocol.file.allow=always"]
        subprocess.run(argv, check=True, capture_output=True, text=True)


def _checkout(cart: Path) -> tuple[Path, Path]:
    sdk = cart.parents[2]
    arena = sdk.parent
    for repo in (sdk, arena):
        _git(repo, "init", "-q", "-b", "jazzy")
        _git(repo, "commit", "-q", "--allow-empty", "-m", "base")
    return arena, sdk


PUBLIC = "https://example.org/cart.git"


def test_unroll_points_unchanged_public_meshes_at_the_source_repo(cart: Path, upstream: Path) -> None:
    arena, sdk = _checkout(cart)
    path = cart / "meshes" / FILE
    path.write_text(path.read_text().replace(upstream.as_uri(), PUBLIC))
    before = digest(cart)
    done = unroll(arena, cart, "<robot name='cart'/>", "auto")
    assert done.meshes == "upstream"
    assert (cart / MESHES_FILE).is_file() and digest(cart) == before
    assert unroll(arena, cart, "<robot name='cart'/>", "auto") == done
    assert [command.run.split()[3] for command in done.commands if command.outward] == ["push", "push"]
    _run(done.commands, {PUBLIC: upstream.as_uri()})
    modules = _git(sdk, "config", "-f", ".gitmodules", "--list")
    assert "submodule.arena_robots/robots/cart/meshes.robot=cart" in modules and ".update=none" in modules
    assert "sparse=cart_description/meshes tools/grip_description/meshes" in modules
    assert _git(sdk, "rev-parse", "HEAD:arena_robots/robots/cart/meshes") == _git(upstream, "rev-parse", "HEAD")
    assert (cart / MESHES_FILE).is_file() and (sdk / "arena_robots/tests/golden/cart_default.urdf").is_file()
    assert not [finding for finding in findings(cart, cart) if finding.check in ("import.attribution", "import.license")]
    assert _git(sdk, "status", "--porcelain") == "" and _git(arena, "log", "-1", "--format=%s") == "arena_robots: add cart"


def test_unroll_puts_changed_meshes_into_an_own_repo(cart: Path, tmp_path: Path) -> None:
    arena, sdk = _checkout(cart)
    done = unroll(arena, cart, None, "auto")
    assert done.meshes == "mirror" and "local source" in done.reason
    with pytest.raises(RobotImportError, match="does not fit"):
        unroll(arena, cart, None, "upstream")
    assert any(command.outward and command.run.startswith("gh repo create arena-robots/cart") for command in done.commands)
    mirror = tmp_path / "mirror.git"
    _git(tmp_path, "init", "-q", "--bare", "-b", "main", str(mirror))
    _run(done.commands, {"https://github.com/arena-robots/cart.git": mirror.as_uri()})
    assert (cart / "meshes" / ".git").is_file()
    assert _git(sdk, "rev-parse", "HEAD:arena_robots/robots/cart/meshes") == _git(cart / "meshes", "rev-parse", "HEAD")
    assert not [finding for finding in findings(cart, cart) if finding.check in ("import.attribution", "import.license")]
