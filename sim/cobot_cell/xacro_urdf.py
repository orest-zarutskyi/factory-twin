"""Expand a ROS xacro robot description to plain URDF without a ROS install (D2).

xacro resolves `$(find <pkg>)` through `ament_index_python`, which only exists in a ROS 2
environment. This module installs a stand-in `ament_index_python.packages` that maps package
names to folders given on the command line, then runs xacro. `package://` URIs in the output
are left as they are: the Isaac Sim URDF importer resolves them from `ros_package_paths`.

    python -m sim.cobot_cell.xacro_urdf <robot.urdf.xacro> --package ur_description=<dir> \\
        --arg ur_type=ur10e --arg name=ur10e -o ur10e.urdf

Pure Python (needs `xacro` from PyPI); runs in the repo venv.
"""

from __future__ import annotations

import argparse
import sys
import types
import xml.etree.ElementTree as ET
from collections.abc import Mapping, Sequence
from pathlib import Path


class PackageNotFound(KeyError):
    pass


def install_package_index(packages: Mapping[str, Path]) -> None:
    """Make `ament_index_python.packages.get_package_share_directory` answer from `packages`."""

    def get_package_share_directory(name: str) -> str:
        if name not in packages:
            raise PackageNotFound(
                f"package {name!r} not given; known: {', '.join(sorted(packages))}"
            )
        return str(Path(packages[name]).resolve())

    root = types.ModuleType("ament_index_python")
    mod = types.ModuleType("ament_index_python.packages")
    mod.get_package_share_directory = get_package_share_directory
    mod.PackageNotFoundError = PackageNotFound
    root.packages = mod
    sys.modules["ament_index_python"] = root
    sys.modules["ament_index_python.packages"] = mod


def expand(xacro_file: Path, packages: Mapping[str, Path], args: Mapping[str, str]) -> str:
    """xacro -> URDF text."""
    install_package_index(packages)
    import xacro

    doc = xacro.process_file(str(xacro_file), mappings=dict(args))
    return doc.toprettyxml(indent="  ")


def summarize(urdf_text: str) -> dict[str, object]:
    """Links, joints by type, actuated joints with limits, mesh URIs."""
    root = ET.fromstring(urdf_text)
    joints = root.findall("joint")
    actuated = []
    for j in joints:
        if j.get("type") in ("revolute", "continuous", "prismatic"):
            limit = j.find("limit")
            actuated.append(
                {
                    "name": j.get("name"),
                    "type": j.get("type"),
                    "lower": float(limit.get("lower", "nan")) if limit is not None else None,
                    "upper": float(limit.get("upper", "nan")) if limit is not None else None,
                    "effort": float(limit.get("effort", "nan")) if limit is not None else None,
                    "velocity": float(limit.get("velocity", "nan")) if limit is not None else None,
                }
            )
    types_count: dict[str, int] = {}
    for j in joints:
        types_count[j.get("type")] = types_count.get(j.get("type"), 0) + 1
    meshes = sorted({m.get("filename") for m in root.iter("mesh")})
    return {
        "robot": root.get("name"),
        "links": len(root.findall("link")),
        "joints": types_count,
        "actuated": actuated,
        "meshes": meshes,
        "ros2_control": root.find("ros2_control") is not None,
    }


def _pairs(items: Sequence[str], what: str) -> dict[str, str]:
    out = {}
    for item in items:
        key, sep, value = item.partition("=")
        if not sep or not key:
            raise SystemExit(f"--{what} expects NAME=VALUE, got {item!r}")
        out[key] = value
    return out


def main(argv: Sequence[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("xacro_file", type=Path)
    p.add_argument("--package", action="append", default=[], help="NAME=DIR, repeatable")
    p.add_argument("--arg", action="append", default=[], help="xacro arg NAME=VALUE, repeatable")
    p.add_argument("-o", "--out", type=Path, required=True)
    a = p.parse_args(argv)
    packages = {k: Path(v) for k, v in _pairs(a.package, "package").items()}
    text = expand(a.xacro_file, packages, _pairs(a.arg, "arg"))
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(text, encoding="utf-8")
    s = summarize(text)
    print(
        f"{a.out}: robot {s['robot']}, {s['links']} links, joints {s['joints']}, "
        f"{len(s['actuated'])} actuated, {len(s['meshes'])} meshes"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
