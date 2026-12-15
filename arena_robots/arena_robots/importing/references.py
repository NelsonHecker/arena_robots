"""References between the files of a robot description: package URIs, $(find pkg) paths and relative file names."""

from __future__ import annotations

import re
import typing
from collections.abc import Callable

MESH_SUFFIXES = frozenset({".stl", ".dae", ".obj", ".mtl", ".glb", ".gltf", ".ply", ".bin", ".png", ".jpg", ".jpeg", ".tga", ".tif", ".tiff", ".bmp"})
TEXT_SUFFIXES = frozenset({".urdf", ".xacro", ".xml", ".yaml", ".yml", ".gazebo", ".trans", ".transmission", ".srdf", ".sdf"})

_REST = r"(?:/(?:\$\{[^}]*\}|\$\([^)]*\)|[^\s\"'<>{}$()])*)?"
_PACKAGE = re.compile(rf"(?P<scheme>package://|model://|(?:file://)?\$\(find(?:-pkg-share)?\s+)(?P<pkg>[A-Za-z0-9_-]+)(?P<close>\)?)(?P<rest>{_REST})")
_RELATIVE = re.compile(r"(?P<head><(?:xacro:include|mesh)\b[^>]*?\bfilename\s*=\s*)(?P<quote>[\"'])(?P<path>(?![a-z]+://|/|\$)[^\"']+)(?P=quote)")
_COMMENT = re.compile(r"(<!--.*?-->)", re.DOTALL)
_DYNAMIC = re.compile(r"\$\{[^}]*\}|\$\([^)]*\)")
_DYNAMIC_PACKAGE = re.compile(r"(?:package://|model://)\$[{(][^\s\"'<>]*|\$\(find\s+\$[^\s\"'<>]*")


class Reference(typing.NamedTuple):
    """One reference, ``package`` is None for a path relative to the file that holds it."""

    package: str | None
    path: str
    find: bool

    @property
    def pattern(self) -> str:
        """The path with every xacro expression as a wildcard."""
        return _DYNAMIC.sub("*", self.path)

    def __str__(self) -> str:
        if self.package is None:
            return self.path
        return f"$(find {self.package})/{self.path}" if self.find else f"package://{self.package}/{self.path}"


def rewrite(text: str, replace: Callable[[Reference], str | None]) -> str:
    """``text`` with every reference outside comments replaced, ``None`` keeps one as it is."""

    def package(match: re.Match[str]) -> str:
        find = "find" in match["scheme"]
        if find != bool(match["close"]):
            return match[0]
        new = replace(Reference(match["pkg"], match["rest"].lstrip("/"), find))
        if new is None:
            return match[0]
        return f"file://{new}" if match["scheme"].startswith("file://") and new.startswith("$(find") else new

    def relative(match: re.Match[str]) -> str:
        new = replace(Reference(None, match["path"], "include" in match["head"]))
        return match[0] if new is None else f"{match['head']}{match['quote']}{new}{match['quote']}"

    parts = _COMMENT.split(text)
    return "".join(part if part.startswith("<!--") else _RELATIVE.sub(relative, _PACKAGE.sub(package, part)) for part in parts)


def references(text: str) -> list[Reference]:
    """Every reference outside comments, in order."""
    found: list[Reference] = []

    def collect(reference: Reference) -> None:
        found.append(reference)

    rewrite(text, collect)
    return list(dict.fromkeys(found))


def dynamic_packages(text: str) -> list[str]:
    """References whose package name is itself an expression."""
    return list(dict.fromkeys(match for part in _COMMENT.split(text) if not part.startswith("<!--") for match in _DYNAMIC_PACKAGE.findall(part)))


_DAE_IMAGE = re.compile(r"<init_from>\s*([^<]+?)\s*</init_from>")
_OBJ_MATERIAL = re.compile(r"^\s*mtllib\s+(.+?)\s*$", re.MULTILINE)
_MTL_MAP = re.compile(r"^\s*(?:map_\w+|bump|disp|norm)\s+(?:-\S+\s+\S+\s+)*(\S+)\s*$", re.MULTILINE)
_GLTF_URI = re.compile(r'"uri"\s*:\s*"(?!data:)([^"]+)"')
_SIDE_FILES = {".dae": _DAE_IMAGE, ".obj": _OBJ_MATERIAL, ".mtl": _MTL_MAP, ".gltf": _GLTF_URI}


def side_files(suffix: str, data: bytes) -> list[str]:
    """Materials, textures and buffers a mesh file names, relative to it."""
    pattern = _SIDE_FILES.get(suffix.lower())
    if pattern is None:
        return []
    names = pattern.findall(data.decode(errors="replace"))
    return [name.removeprefix("file://") for name in dict.fromkeys(names) if not name.startswith(("http:", "https:", "#", "/"))]
