"""A2: optimize a converted CAD asset for real-time simulation. Pure ``pxr`` (usd-core), no Kit.

Steps, in order:

1. **Units.** Bake a uniform scale into the geometry so the asset is in metres
   (``metersPerUnit = 1``). ``scale_fix`` corrects assets modelled at the wrong size
   (the GrabCAD transformer is 10x too small, see ``pipeline/ingest/README.md``).
   Only Z-up input is supported.
2. **Instancing.** The converter already turns repeated parts into instanceable references.
   This step merges instancing sources whose geometry and materials are identical (for
   example mirrored copies saved as separate parts), so USD builds fewer prototypes.
3. **Small parts.** Deactivate parts whose world bounding box is smaller than ``min_part_size_m``
   on every axis. Deactivation keeps the data in the layer and can be undone.
4. **Normals.** Remove normals that cannot be right (wrong count, zero length, NaN), so the
   renderer recomputes them.

Usage (repo venv or Isaac Sim Python)::

    python -m pipeline.ingest.optimize <in>.usd <out>.usd --scale-fix 10 --json report.json
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from collections.abc import Sequence
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

# Gprims whose size lives in attributes other than ``points`` would need extra handling.
_SUPPORTED_GPRIMS = (UsdGeom.Mesh, UsdGeom.BasisCurves, UsdGeom.Points)


# --- 1. units -----------------------------------------------------------------------------


def _scaled(name: str, value, k: float):
    """``value`` of attribute ``name`` under a uniform scale ``k``, or None if not positional."""
    if name in ("points", "extent"):
        return Vt.Vec3fArray([v * k for v in value])
    if name.startswith("xformOp:translate"):
        return value * k
    if name.startswith("xformOp:transform"):
        m = Gf.Matrix4d(value)
        m.SetTranslateOnly(m.ExtractTranslation() * k)
        return m
    return None


def scale_layer(layer: Sdf.Layer, k: float) -> int:
    """Scale every positional attribute in ``layer`` by ``k`` (defaults and time samples).

    Uniform scaling commutes with rotations, so scaling points and the translation part of
    every transform scales the whole assembly. Returns the number of attributes changed.
    """
    attr_paths: list[Sdf.Path] = []
    layer.Traverse(
        Sdf.Path.absoluteRootPath,
        lambda p: attr_paths.append(p) if p.IsPropertyPath() else None,
    )
    changed = 0
    for path in attr_paths:
        spec = layer.GetAttributeAtPath(path)
        if spec is None:
            continue
        name = path.name
        touched = False
        if spec.HasDefaultValue() and spec.default is not None:
            new = _scaled(name, spec.default, k)
            if new is not None:
                spec.default = new
                touched = True
        for t in layer.ListTimeSamplesForPath(path):
            new = _scaled(name, layer.QueryTimeSample(path, t), k)
            if new is not None:
                layer.SetTimeSample(path, t, new)
                touched = True
        changed += touched
    return changed


def normalize_units(stage: Usd.Stage, scale_fix: float = 1.0) -> dict[str, object]:
    """Bake ``metersPerUnit * scale_fix`` into the geometry and set ``metersPerUnit = 1``."""
    if UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z:
        raise ValueError("only Z-up assets are supported")
    for prim in stage.TraverseAll():
        if prim.IsA(UsdGeom.Gprim) and not any(prim.IsA(t) for t in _SUPPORTED_GPRIMS):
            raise ValueError(f"cannot scale {prim.GetTypeName()} at {prim.GetPath()}")
    mpu = UsdGeom.GetStageMetersPerUnit(stage)
    k = mpu * scale_fix
    attrs = scale_layer(stage.GetRootLayer(), k) if k != 1.0 else 0
    UsdGeom.SetStageMetersPerUnit(stage, UsdGeom.LinearUnits.meters)
    return {"meters_per_unit_in": mpu, "scale_fix": scale_fix, "factor": k, "attributes": attrs}


# --- 2. instancing ------------------------------------------------------------------------


def _internal_ref(prim: Usd.Prim) -> Sdf.Path | None:
    """Target of the single internal reference authored on ``prim`` in the root layer."""
    spec = prim.GetStage().GetRootLayer().GetPrimAtPath(prim.GetPath())
    if spec is None:
        return None
    refs = list(spec.referenceList.GetAddedOrExplicitItems())
    if len(refs) != 1 or refs[0].assetPath:
        return None
    return refs[0].primPath


def _geometry_hash(stage: Usd.Stage, root: Sdf.Path) -> str:
    """Hash of a subtree's geometry, transforms and materials; prim names are ignored."""
    h = hashlib.sha1()
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root), Usd.PrimAllPrimsPredicate):
        h.update(prim.GetTypeName().encode())
        if prim.IsA(UsdGeom.Xformable):
            m = UsdGeom.Xformable(prim).GetLocalTransformation()
            h.update(repr([round(v, 6) for row in m for v in row]).encode())
        if prim.IsA(UsdGeom.Mesh):
            mesh = UsdGeom.Mesh(prim)
            for attr in (
                mesh.GetFaceVertexCountsAttr(),
                mesh.GetFaceVertexIndicesAttr(),
                mesh.GetPointsAttr(),
            ):
                h.update(repr(attr.Get()).encode())
            color = UsdGeom.PrimvarsAPI(prim).GetPrimvar("displayColor")
            if color:
                h.update(repr(color.ComputeFlattened()).encode())
        if prim.IsA(UsdShade.Shader):
            for inp in sorted(UsdShade.Shader(prim).GetInputs(), key=lambda i: i.GetBaseName()):
                h.update(f"{inp.GetBaseName()}={inp.Get()!r}".encode())
        bound, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
        if bound:
            # The converter puts a Looks scope inside every source: compare such bindings
            # by their path relative to the source, so equal copies hash the same.
            path = bound.GetPath()
            h.update(str(path.MakeRelativePath(root) if path.HasPrefix(root) else path).encode())
    return h.hexdigest()


def merge_duplicate_sources(stage: Usd.Stage) -> dict[str, object]:
    """Point instances of identical instancing sources at one source and remove the others."""
    users: dict[Sdf.Path, list[Usd.Prim]] = {}
    for prim in stage.Traverse():
        if prim.IsInstanceable():
            target = _internal_ref(prim)
            if target is not None:
                users.setdefault(target, []).append(prim)

    canonical: dict[str, Sdf.Path] = {}
    merged: list[list[str]] = []
    for target in sorted(users, key=str):
        key = _geometry_hash(stage, target)
        if key not in canonical:
            canonical[key] = target
            continue
        keep = canonical[key]
        for prim in users[target]:
            refs = prim.GetReferences()
            refs.ClearReferences()
            refs.AddInternalReference(keep)
        stage.RemovePrim(target)
        merged.append([str(keep), str(target)])
    return {"sources_in": len(users), "sources_out": len(canonical), "merged": merged}


# --- 3. small parts -----------------------------------------------------------------------


def _parts(stage: Usd.Stage) -> list[Usd.Prim]:
    """Instances, plus meshes that are not inside an instance."""
    out = []
    it = iter(Usd.PrimRange(stage.GetPseudoRoot()))
    for prim in it:
        if prim.IsInstance():
            out.append(prim)
            it.PruneChildren()
        elif prim.IsA(UsdGeom.Mesh):
            out.append(prim)
    return out


def _triangles(prim: Usd.Prim) -> int:
    total = 0
    for p in Usd.PrimRange(prim, Usd.TraverseInstanceProxies()):
        if p.IsA(UsdGeom.Mesh):
            counts = UsdGeom.Mesh(p).GetFaceVertexCountsAttr().Get() or []
            total += sum(max(n - 2, 0) for n in counts)
    return total


def drop_small_parts(stage: Usd.Stage, min_part_size_m: float) -> dict[str, object]:
    """Deactivate parts whose world bounding box is below ``min_part_size_m`` on every axis."""
    mpu = UsdGeom.GetStageMetersPerUnit(stage)
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    dropped, tris = [], 0
    smallest = math.inf
    for prim in _parts(stage):
        size = max(cache.ComputeWorldBound(prim).ComputeAlignedRange().GetSize()) * mpu
        smallest = min(smallest, size)
        if size < min_part_size_m:
            tris += _triangles(prim)
            dropped.append(str(prim.GetPath()))
    for path in dropped:
        stage.GetPrimAtPath(path).SetActive(False)
    return {
        "min_part_size_m": min_part_size_m,
        "smallest_part_m": None if smallest == math.inf else round(smallest, 5),
        "dropped": len(dropped),
        "dropped_triangles": tris,
        "dropped_paths": dropped,
    }


# --- 4. normals ---------------------------------------------------------------------------


def _normals_problem(mesh: UsdGeom.Mesh) -> str | None:
    primvar = UsdGeom.PrimvarsAPI(mesh).GetPrimvar("normals")
    if primvar and primvar.HasAuthoredValue():
        normals = primvar.ComputeFlattened()
        interp = primvar.GetInterpolation()
    else:
        attr = mesh.GetNormalsAttr()
        if not attr.HasAuthoredValue():
            return None
        normals = attr.Get()
        interp = mesh.GetNormalsInterpolation()
    points = mesh.GetPointsAttr().Get() or []
    counts = mesh.GetFaceVertexCountsAttr().Get() or []
    expected = {
        UsdGeom.Tokens.vertex: len(points),
        UsdGeom.Tokens.varying: len(points),
        UsdGeom.Tokens.faceVarying: sum(counts),
        UsdGeom.Tokens.uniform: len(counts),
        UsdGeom.Tokens.constant: 1,
    }.get(interp)
    if normals is None or len(normals) != expected:
        return "count"
    for n in normals:
        if any(math.isnan(c) for c in n):
            return "nan"
        if n.GetLength() < 1e-6:
            return "zero"
    return None


def fix_normals(stage: Usd.Stage) -> dict[str, object]:
    """Remove invalid authored normals on every unique mesh; the renderer recomputes them."""
    checked, fixed = 0, {}
    for prim in stage.TraverseAll():
        if not prim.IsA(UsdGeom.Mesh):
            continue
        checked += 1
        problem = _normals_problem(UsdGeom.Mesh(prim))
        if problem:
            prim.RemoveProperty("primvars:normals")
            prim.RemoveProperty("primvars:normals:indices")
            prim.RemoveProperty("normals")
            fixed[str(prim.GetPath())] = problem
    return {"meshes_checked": checked, "fixed": len(fixed), "problems": fixed}


# --- pipeline -----------------------------------------------------------------------------


def optimize(
    src: Path, dst: Path, *, scale_fix: float = 1.0, min_part_size_m: float = 0.0
) -> dict[str, object]:
    """Write an optimized copy of single-layer asset ``src`` to ``dst`` and return a report."""
    src, dst = Path(src), Path(dst)
    if src.resolve() == dst.resolve():
        raise ValueError("dst must differ from src")
    src_layer = Sdf.Layer.FindOrOpen(str(src))
    if src_layer is None:
        raise FileNotFoundError(src)
    if src_layer.subLayerPaths:
        raise ValueError("assets with sublayers are not supported")
    dst.parent.mkdir(parents=True, exist_ok=True)
    layer = Sdf.Layer.CreateNew(str(dst))
    layer.TransferContent(src_layer)
    stage = Usd.Stage.Open(layer, Usd.Stage.LoadAll)

    report = {
        "units": normalize_units(stage, scale_fix),
        "instancing": merge_duplicate_sources(stage),
        "small_parts": drop_small_parts(stage, min_part_size_m),
        "normals": fix_normals(stage),
    }
    layer.Save()
    return report


def main(argv: Sequence[str] | None = None) -> int:
    from pipeline.ingest.usd_stats import stage_stats

    p = argparse.ArgumentParser(description="Optimize a converted CAD asset (A2).")
    p.add_argument("src", type=Path)
    p.add_argument("dst", type=Path)
    p.add_argument("--scale-fix", type=float, default=1.0, help="extra uniform scale (default 1)")
    p.add_argument(
        "--min-part-size",
        type=float,
        default=0.0,
        help="deactivate parts smaller than this on every axis, in metres (default 0: off)",
    )
    p.add_argument("--json", type=Path, help="write report with before/after stats here")
    args = p.parse_args(argv)
    if args.scale_fix <= 0 or args.min_part_size < 0:
        p.error("--scale-fix must be > 0 and --min-part-size >= 0")

    before = stage_stats(args.src, open_repeat=10)
    report = optimize(
        args.src, args.dst, scale_fix=args.scale_fix, min_part_size_m=args.min_part_size
    )
    result = {"report": report, "before": before, "after": stage_stats(args.dst, open_repeat=10)}
    text = json.dumps(result, indent=2)
    if args.json:
        args.json.write_text(text + "\n", encoding="utf-8")
    b, a = result["before"], result["after"]
    print(
        f"bbox {b['bbox_size_m']} -> {a['bbox_size_m']} m; "
        f"prototypes {b['prototypes']} -> {a['prototypes']}; "
        f"drawn tris {b['expanded']['triangles']} -> {a['expanded']['triangles']}; "
        f"normals fixed {report['normals']['fixed']}"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
