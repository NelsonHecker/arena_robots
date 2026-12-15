"""License of fetched files: identified from the license text and the package manifest, with the redistribution verdict."""

from __future__ import annotations

import re
import typing
import xml.etree.ElementTree as ET
from collections.abc import Iterable
from pathlib import Path

from arena_assets.importers import License

UNKNOWN = "unknown"

_TEXTS: tuple[tuple[str, tuple[str, ...]], ...] = (
    ("CC-BY-NC-SA-4.0", ("attribution-noncommercial-sharealike",)),
    ("CC-BY-NC-ND-4.0", ("attribution-noncommercial-noderivatives",)),
    ("CC-BY-NC-4.0", ("attribution-noncommercial",)),
    ("CC-BY-ND-4.0", ("attribution-noderivatives",)),
    ("CC-BY-SA-4.0", ("attribution-sharealike",)),
    ("CC-BY-4.0", ("creative commons", "attribution 4.0")),
    ("CC0-1.0", ("cc0 1.0 universal",)),
    ("AGPL-3.0", ("gnu affero general public license", "version 3")),
    ("LGPL-3.0", ("gnu lesser general public license", "version 3")),
    ("LGPL-2.1", ("gnu lesser general public license", "version 2.1")),
    ("GPL-3.0", ("gnu general public license", "version 3")),
    ("GPL-2.0", ("gnu general public license", "version 2")),
    ("MPL-2.0", ("mozilla public license", "2.0")),
    ("Apache-2.0", ("apache license", "version 2.0")),
    ("BSD-3-Clause", ("redistribution and use in source and binary forms", "endorse or promote")),
    ("BSD-2-Clause", ("redistribution and use in source and binary forms",)),
    ("MIT", ("permission is hereby granted, free of charge",)),
)

_DECLARED: tuple[tuple[str, str], ...] = (
    (r"cc.?by.?nc.?sa", "CC-BY-NC-SA-4.0"),
    (r"cc.?by.?nc.?nd", "CC-BY-NC-ND-4.0"),
    (r"cc.?by.?nc", "CC-BY-NC-4.0"),
    (r"cc.?by.?nd", "CC-BY-ND-4.0"),
    (r"cc.?by.?sa", "CC-BY-SA-4.0"),
    (r"cc.?by", "CC-BY-4.0"),
    (r"cc.?0", "CC0-1.0"),
    (r"agpl", "AGPL-3.0"),
    (r"lgpl.*2", "LGPL-2.1"),
    (r"lgpl", "LGPL-3.0"),
    (r"gpl.*2", "GPL-2.0"),
    (r"gpl", "GPL-3.0"),
    (r"mpl|mozilla", "MPL-2.0"),
    (r"apache", "Apache-2.0"),
    (r"bsd.*3|3.*bsd", "BSD-3-Clause"),
    (r"bsd.*2|2.*bsd", "BSD-2-Clause"),
    (r"bsd", "BSD"),
    (r"\bmit\b", "MIT"),
)

_SHARE_ALIKE = re.compile(r"-SA-|GPL|MPL")
_PERMISSIVE = re.compile(r"^(Apache|BSD|MIT|CC0|CC-BY-\d)")
_FILE = re.compile(r"^(license|licence|copying)(\.(txt|md|rst))?$", re.IGNORECASE)
_OTHER_FILE = re.compile(r"^(license|licence|copying)", re.IGNORECASE)


class Package(typing.NamedTuple):
    """Name, declared licenses and authors of a package.xml."""

    name: str
    licenses: tuple[str, ...]
    authors: tuple[str, ...]


def read_package(path: Path) -> Package | None:
    """The manifest at ``path``, ``None`` when it is no package manifest."""
    try:
        root = ET.parse(path).getroot()
    except (ET.ParseError, OSError):
        return None
    name = (root.findtext("name") or "").strip()
    if root.tag != "package" or not name:
        return None
    texts = [(node.text or "").strip() for node in root.findall("license")]
    people = [(node.text or "").strip() for tag in ("author", "maintainer") for node in root.findall(tag)]
    return Package(name, tuple(text for text in texts if text and "todo" not in text.lower()), tuple(dict.fromkeys(person for person in people if person)))


def identify_text(text: str) -> str:
    """SPDX identifier of a license text, ``unknown`` when none matches."""
    flat = " ".join(text.lower().split())
    return next((spdx for spdx, needles in _TEXTS if all(needle in flat for needle in needles)), UNKNOWN)


def identify_name(name: str) -> str:
    """SPDX identifier of a declared license name, ``unknown`` when none matches."""
    lowered = name.lower()
    return next((spdx for pattern, spdx in _DECLARED if re.search(pattern, lowered)), UNKNOWN)


def verdict_of(spdx: str) -> License:
    """Whether a license lets Arena redistribute a modified copy."""
    if "-ND-" in spdx:
        return License.NO
    if "-NC-" in spdx:
        return License.NC
    if _SHARE_ALIKE.search(spdx):
        return License.SA
    return License.YES if _PERMISSIVE.match(spdx) else License.UNCLEAR


def within(path: Path, root: Path) -> bool:
    """Whether ``path`` with its links followed is a file or directory of the tree at ``root``, git metadata excluded."""
    real, top = path.resolve(), root.resolve()
    return real.is_relative_to(top) and ".git" not in real.relative_to(top).parts


def nearest_file(path: Path, root: Path) -> Path | None:
    """The license file in the closest directory from ``path`` up to ``root``."""
    directory = path if path.is_dir() else path.parent
    while True:
        names = sorted(entry for entry in directory.iterdir() if entry.is_file() and within(entry, root))
        for pattern in (_FILE, _OTHER_FILE):
            if found := next((entry for entry in names if pattern.match(entry.name)), None):
                return found
        if directory == root:
            return None
        directory = directory.parent


def resolve(text: str | None, declared: Iterable[str]) -> tuple[str, License]:
    """License and verdict of files under a license text and the manifest's declarations, unclear where the two disagree."""
    names = list(declared)
    stated = {identify_name(name) for name in names}
    if text is None:
        if len(stated) == 1:
            spdx = stated.pop()
            return (spdx, verdict_of(spdx)) if spdx != UNKNOWN else (names[0], License.UNCLEAR)
        return " and ".join(names) or UNKNOWN, License.UNCLEAR
    spdx = identify_text(text)
    agrees = not stated or any(name == spdx or (name == "BSD" and spdx.startswith("BSD-")) for name in stated)
    if spdx != UNKNOWN and agrees:
        return spdx, verdict_of(spdx)
    return f"{spdx} (license file), {', '.join(names) or 'none'} (package.xml)", License.UNCLEAR
