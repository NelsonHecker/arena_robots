"""Preflight verdicts of imported robots, kept per simulator with the state of the files they were reached on."""

from __future__ import annotations

import json
import re
import time
import typing
from pathlib import Path

_ROW = re.compile(r"\bpreflight-(?P<robot>[A-Za-z0-9_.-]+)\s+(?P<verdict>wedged|weak|ok)\s+(?P<episodes>\d+/\d+)\s+(?P<weak>\d+)\s+(?P<progress>\S+)")


def parse(log: str) -> dict[str, dict[str, str]]:
    """Verdict rows of a preflight log by robot."""
    return {match["robot"]: {"verdict": match["verdict"], "episodes": match["episodes"], "worst_progress": match["progress"]} for match in _ROW.finditer(log)}


def _path(root: Path, robot: str) -> Path:
    return root / "robots_import" / f"{robot}.json"


def load(root: Path, robot: str) -> dict[str, dict[str, typing.Any]]:
    """Stored verdicts of a robot by simulator."""
    try:
        return json.loads(_path(root, robot).read_text())
    except (OSError, ValueError):
        return {}


def record(root: Path, robot: str, sim: str, verdict: dict[str, str], digest: str) -> None:
    path = _path(root, robot)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({**load(root, robot), sim: {**verdict, "digest": digest, "at": time.strftime("%Y-%m-%dT%H:%M:%S%z")}}, indent=2))


def open_simulators(root: Path, robot: str, sims: list[str], digest: str) -> dict[str, str]:
    """Simulators without an ok verdict on the current files, with the reason."""
    stored = load(root, robot)
    out = {}
    for sim in sims:
        entry = stored.get(sim)
        if entry is None:
            out[sim] = "not run"
        elif entry["digest"] != digest:
            out[sim] = "run on older files"
        elif entry["verdict"] != "ok":
            out[sim] = entry["verdict"]
    return out
