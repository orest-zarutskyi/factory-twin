"""Geometry and composition metrics for a USD asset. Pure ``pxr`` (usd-core), no Kit.

Used by the A1 converter to report what came out of CAD, and by A2 to compare
before/after optimization. Two views are counted:

* **authored**: what is stored in the layers (instance prototypes counted once);
* **expanded**: what the renderer draws (every instance counted), via instance proxies.
"""

from __future__ import annotations

import argparse
import json
import statistics
import sys
import time
from collections.abc import Sequence
from pathlib import Path

from pxr import Usd, UsdGeom, UsdShade


def triangle_count(face_vertex_counts: Sequence[int]) -> int:
    """Triangles after fan triangulation: an n-gon gives n - 2 (degenerate faces give 0)."""
    return sum(max(n - 2, 0) for n in face_vertex_counts)


def _layer_files(stage: Usd.Stage) -> list[Path]:
    files = []
    for layer in stage.GetUsedLayers():
        path = layer.realPath
        if path and Path(path).is_file():
            files.append(Path(path))
    return files


def open_time_s(path: Path, repeat: int = 1) -> float:
    """Median wall time of ``Usd.Stage.Open`` (composition and payloads), fresh stage each time."""
    if repeat < 1:
        raise ValueError("repeat must be >= 1")
    times = []
    for _ in range(repeat):
        t0 = time.perf_counter()
        stage = Usd.Stage.Open(str(path), Usd.Stage.LoadAll)
        times.append(time.perf_counter() - t0)
        if stage is None:
            raise ValueError(f"cannot open USD stage: {path}")
        del stage  # release the layers, so the next open reads the file again
    return statistics.median(times)


def stage_stats(path: Path, open_repeat: int = 1) -> dict[str, object]:
    """Open ``path`` and return metrics. ``open_s`` is the median of ``open_repeat`` opens."""
    if not Path(path).is_file():
        raise FileNotFoundError(path)
    open_s = open_time_s(path, open_repeat)
    stage = Usd.Stage.Open(str(path), Usd.Stage.LoadAll)

    # Unique geometry: the stage without descending into instances, plus each prototype once.
    # Traverse() skips abstract (class) prims, so instancing sources defined as classes are
    # not counted twice.
    authored = {"prims": 0, "meshes": 0, "triangles": 0, "points": 0}
    unique_prims = list(stage.Traverse())
    for proto in stage.GetPrototypes():
        unique_prims.extend(Usd.PrimRange(proto))
    for prim in unique_prims:
        authored["prims"] += 1
        if prim.IsA(UsdGeom.Mesh):
            mesh = UsdGeom.Mesh(prim)
            authored["meshes"] += 1
            authored["triangles"] += triangle_count(mesh.GetFaceVertexCountsAttr().Get() or [])
            authored["points"] += len(mesh.GetPointsAttr().Get() or [])

    expanded = {"prims": 0, "meshes": 0, "triangles": 0}
    instances = 0
    materials = 0
    for prim in Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
        if prim.IsPseudoRoot():
            continue
        expanded["prims"] += 1
        if prim.IsInstance():
            instances += 1
        if prim.IsA(UsdShade.Material) and not prim.IsInstanceProxy():
            materials += 1
        if prim.IsA(UsdGeom.Mesh):
            expanded["meshes"] += 1
            counts = UsdGeom.Mesh(prim).GetFaceVertexCountsAttr().Get() or []
            expanded["triangles"] += triangle_count(counts)

    mpu = UsdGeom.GetStageMetersPerUnit(stage)
    bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    rng = bbox_cache.ComputeWorldBound(stage.GetPseudoRoot()).ComputeAlignedRange()
    size = [0.0, 0.0, 0.0] if rng.IsEmpty() else [float(v) for v in rng.GetSize()]

    files = _layer_files(stage)
    default_prim = stage.GetDefaultPrim()
    return {
        "path": str(path),
        "open_s": round(open_s, 4),
        "open_repeat": open_repeat,
        "file_size_mb": round(sum(f.stat().st_size for f in files) / 2**20, 3),
        "layer_files": len(files),
        "default_prim": str(default_prim.GetPath()) if default_prim else None,
        "up_axis": str(UsdGeom.GetStageUpAxis(stage)),
        "meters_per_unit": mpu,
        "bbox_size_m": [round(v * mpu, 4) for v in size],
        "authored": authored,
        "expanded": expanded,
        "instances": instances,
        "prototypes": len(stage.GetPrototypes()),
        "materials": materials,
    }


def main(argv: Sequence[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="Print USD asset metrics as JSON.")
    p.add_argument("usd", type=Path)
    p.add_argument("--json", type=Path, help="also write metrics to this file")
    p.add_argument("--repeat", type=int, default=10, help="opens for the median open time")
    args = p.parse_args(argv)
    stats = stage_stats(args.usd, open_repeat=args.repeat)
    text = json.dumps(stats, indent=2)
    print(text)
    if args.json:
        args.json.write_text(text + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
