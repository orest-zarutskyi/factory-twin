"""SimReady rules: each rule has an ID, a group, a severity and a check over a composed stage.

Rule IDs come from NVIDIA's SimReady Foundation requirement catalog where our check matches
one (the `usd_validation_nvidia` capabilities that ship with `omni.asset_validator.core`
1.22.0 in Isaac Sim 6.2). A rule with no NVIDIA counterpart uses the `FT.` prefix.
Severity follows the catalog wording: "must" is an error, "should" is a warning.
"""

from __future__ import annotations

import math
import re
from collections.abc import Callable, Iterator
from dataclasses import dataclass
from functools import cached_property
from pathlib import Path

from pxr import Sdf, Usd, UsdGeom, UsdPhysics, UsdSemantics, UsdShade

from pipeline.ingest.optimize import normals_problem

ERROR = "error"
WARNING = "warning"

# (prim/spec path, message) as yielded by a check
Finding = tuple[str, str]


@dataclass(frozen=True)
class Rule:
    id: str
    group: str
    severity: str
    title: str
    nvidia: str  # "exact", "partial" (our check is narrower or stricter) or "" (own rule)
    check: Callable[[Context], Iterator[Finding]]


RULES: dict[str, Rule] = {}


def rule(rule_id: str, group: str, severity: str, title: str, nvidia: str = "exact"):
    """Register a check function under a rule ID."""

    def register(fn: Callable[[Context], Iterator[Finding]]):
        RULES[rule_id] = Rule(rule_id, group, severity, title, nvidia, fn)
        return fn

    return register


class Context:
    """A stage plus prim lists that several rules share, computed once."""

    def __init__(self, stage: Usd.Stage):
        self.stage = stage

    @cached_property
    def prims(self) -> list[Usd.Prim]:
        """Every active, defined prim, instance proxies included; class prims excluded."""
        return list(self.stage.Traverse(Usd.TraverseInstanceProxies()))

    @cached_property
    def unique_prims(self) -> list[Usd.Prim]:
        """Like `prims`, but proxies of the same prototype prim count once (data checks)."""
        seen: set[Sdf.Path] = set()
        out = []
        for prim in self.prims:
            key = prim.GetPrimInPrototype().GetPath() if prim.IsInstanceProxy() else prim.GetPath()
            if key not in seen:
                seen.add(key)
                out.append(prim)
        return out

    @cached_property
    def meshes(self) -> list[UsdGeom.Mesh]:
        return [UsdGeom.Mesh(p) for p in self.unique_prims if p.IsA(UsdGeom.Mesh)]

    @cached_property
    def render_gprims(self) -> list[Usd.Prim]:
        """Gprims a camera sees: purpose default or render (guides and proxies are skipped)."""
        shown = (UsdGeom.Tokens.default_, UsdGeom.Tokens.render)
        return [
            p
            for p in self.prims
            if p.IsA(UsdGeom.Gprim) and UsdGeom.Imageable(p).ComputePurpose() in shown
        ]

    @cached_property
    def rigid_bodies(self) -> list[Usd.Prim]:
        return [p for p in self.prims if p.HasAPI(UsdPhysics.RigidBodyAPI)]

    @cached_property
    def colliders(self) -> list[Usd.Prim]:
        return [p for p in self.prims if p.HasAPI(UsdPhysics.CollisionAPI)]

    @cached_property
    def has_physics(self) -> bool:
        apis = (UsdPhysics.RigidBodyAPI, UsdPhysics.CollisionAPI, UsdPhysics.MassAPI)
        return any(p.HasAPI(api) for p in self.prims for api in apis)

    @cached_property
    def asset_paths(self) -> list[tuple[str, str]]:
        """(where, asset path) for sublayers, references, payloads and asset attributes."""
        found: list[tuple[str, str]] = []
        for layer in self.stage.GetUsedLayers():
            if layer.anonymous:
                continue
            name = Path(layer.realPath or layer.identifier).name
            found += [(f"{name}: subLayers", p) for p in layer.subLayerPaths]
            layer.Traverse(
                Sdf.Path.absoluteRootPath,
                lambda path, lyr=layer, out=found: _collect(lyr, path, out),
            )
        return found

    def subtree(self, prim: Usd.Prim) -> Iterator[Usd.Prim]:
        return iter(Usd.PrimRange(prim, Usd.TraverseInstanceProxies()))


def _collect(layer: Sdf.Layer, path: Sdf.Path, found: list[tuple[str, str]]) -> None:
    name = Path(layer.realPath or layer.identifier).name
    if path.IsPrimPath() or path.IsPrimVariantSelectionPath():
        spec = layer.GetPrimAtPath(path)
        if spec is None:  # a variant set path (/Prim{set=}) has no prim spec of its own
            return
        for arcs in (spec.referenceList, spec.payloadList):
            for arc in arcs.GetAddedOrExplicitItems():
                if arc.assetPath:
                    found.append((f"{name}: {path}", arc.assetPath))
    elif path.IsPropertyPath():
        spec = layer.GetAttributeAtPath(path)
        if spec is None or spec.typeName not in (
            Sdf.ValueTypeNames.Asset,
            Sdf.ValueTypeNames.AssetArray,
        ):
            return
        values = [spec.default] + [
            layer.QueryTimeSample(path, t) for t in layer.ListTimeSamplesForPath(path)
        ]
        for value in values:
            items = value if isinstance(value, Sdf.AssetPathArray) else [value]
            for item in items:
                if isinstance(item, Sdf.AssetPath) and item.path:
                    found.append((f"{name}: {path}", item.path))


# ---------- stage ----------


@rule("UN.001", "stage", ERROR, "Stage specifies upAxis")
def _up_axis_authored(ctx: Context) -> Iterator[Finding]:
    if not ctx.stage.HasAuthoredMetadata(UsdGeom.Tokens.upAxis):
        yield "/", "upAxis is not authored"


@rule("UN.006", "stage", ERROR, 'Stage upAxis is "Z"')
def _up_axis_z(ctx: Context) -> Iterator[Finding]:
    if not ctx.stage.HasAuthoredMetadata(UsdGeom.Tokens.upAxis):
        return  # UN.001 reports it
    axis = UsdGeom.GetStageUpAxis(ctx.stage)
    if axis != UsdGeom.Tokens.z:
        yield "/", f"upAxis is {axis}, expected Z"


@rule("UN.002", "stage", ERROR, "Stage specifies metersPerUnit")
def _mpu_authored(ctx: Context) -> Iterator[Finding]:
    if not UsdGeom.StageHasAuthoredMetersPerUnit(ctx.stage):
        yield "/", "metersPerUnit is not authored"


@rule("UN.007", "stage", ERROR, "Stage metersPerUnit is 1.0")
def _mpu_one(ctx: Context) -> Iterator[Finding]:
    if not UsdGeom.StageHasAuthoredMetersPerUnit(ctx.stage):
        return  # UN.002 reports it
    mpu = UsdGeom.GetStageMetersPerUnit(ctx.stage)
    if not math.isclose(mpu, 1.0, rel_tol=1e-9):
        yield "/", f"metersPerUnit is {mpu}, expected 1.0"


@rule("UN.003", "stage", ERROR, "Stage specifies kilogramsPerUnit when physics is present")
def _kpu_authored(ctx: Context) -> Iterator[Finding]:
    if ctx.has_physics and not UsdPhysics.StageHasAuthoredKilogramsPerUnit(ctx.stage):
        yield "/", "physics schemas are applied but kilogramsPerUnit is not authored"


@rule("HI.004", "stage", ERROR, "Stage specifies a valid defaultPrim")
def _default_prim(ctx: Context) -> Iterator[Finding]:
    if ctx.stage.GetDefaultPrim():
        return
    name = ctx.stage.GetRootLayer().defaultPrim
    yield "/", f"defaultPrim '{name}' does not exist" if name else "defaultPrim is not authored"


@rule("HI.001", "stage", ERROR, "Prim hierarchy has a single root prim")
def _single_root(ctx: Context) -> Iterator[Finding]:
    # Class prims (e.g. the converter's /Prototypes) are not counted: they are not drawn.
    roots = [p.GetName() for p in ctx.stage.GetPseudoRoot().GetChildren()]
    if len(roots) != 1:
        yield "/", f"{len(roots)} root prims: {', '.join(roots) or '-'}"


@rule("HI.003", "stage", ERROR, "Default prim is transformable")
def _root_xformable(ctx: Context) -> Iterator[Finding]:
    root = ctx.stage.GetDefaultPrim()
    if root and not root.IsA(UsdGeom.Xformable):
        yield str(root.GetPath()), f"default prim is a {root.GetTypeName() or 'typeless prim'}"


# ---------- geometry ----------


@rule("VG.002", "geometry", WARNING, "Boundable prims have extents that match their points")
def _extents(ctx: Context) -> Iterator[Finding]:
    for prim in ctx.unique_prims:
        if not prim.IsA(UsdGeom.Boundable):
            continue
        boundable = UsdGeom.Boundable(prim)
        attr = boundable.GetExtentAttr()
        if prim.IsA(UsdGeom.PointBased) and not attr.HasAuthoredValue():
            yield str(prim.GetPath()), "extent is not authored"
            continue
        authored = attr.Get()
        computed = UsdGeom.Boundable.ComputeExtentFromPlugins(boundable, Usd.TimeCode.Default())
        if not computed or len(computed) != 2:
            continue
        if not authored or len(authored) != 2:
            yield str(prim.GetPath()), "extent has no value"
            continue
        tol = 1e-4 * (computed[1] - computed[0]).GetLength() + 1e-9
        if any(abs(authored[i][k] - computed[i][k]) > tol for i in range(2) for k in range(3)):
            yield str(prim.GetPath()), f"extent {_fmt(authored)} does not match {_fmt(computed)}"


@rule("VG.014", "geometry", ERROR, "Mesh topology is valid")
def _topology(ctx: Context) -> Iterator[Finding]:
    for mesh in ctx.meshes:
        problem = topology_problem(mesh)
        if problem:
            yield str(mesh.GetPath()), problem


@rule("VG.019", "geometry", WARNING, "Faces have non-zero area")
def _zero_area(ctx: Context) -> Iterator[Finding]:
    for mesh in ctx.meshes:
        if topology_problem(mesh):
            continue  # VG.014 reports it
        count, total = zero_area_faces(mesh)
        if count:
            yield str(mesh.GetPath()), f"{count} of {total} faces have zero area"


@rule("VG.028", "geometry", ERROR, "Mesh normals are valid")
def _normals(ctx: Context) -> Iterator[Finding]:
    messages = {
        "count": "normals count does not match their interpolation",
        "nan": "normals contain NaN",
        "zero": "normals contain zero-length vectors",
    }
    for mesh in ctx.meshes:
        problem = normals_problem(mesh)
        if problem:
            yield str(mesh.GetPath()), messages[problem]


def topology_problem(mesh: UsdGeom.Mesh) -> str | None:
    """Why a mesh's counts/indices/points do not form valid faces, or None."""
    points = mesh.GetPointsAttr().Get() or []
    counts = mesh.GetFaceVertexCountsAttr().Get() or []
    indices = mesh.GetFaceVertexIndicesAttr().Get() or []
    if not points:
        return "mesh has no points"
    if any(c < 3 for c in counts):
        return "a face has fewer than 3 vertices"
    if sum(counts) != len(indices):
        return f"faceVertexCounts sum to {sum(counts)} but there are {len(indices)} indices"
    bad = [i for i in indices if i < 0 or i >= len(points)]
    if bad:
        return f"{len(bad)} indices out of range 0..{len(points) - 1} (e.g. {bad[0]})"
    return None


def zero_area_faces(mesh: UsdGeom.Mesh, rel_area: float = 1e-12) -> tuple[int, int]:
    """(faces with zero area, all faces). Area by Newell's method; zero is below
    rel_area * (mesh bbox diagonal)^2, so the threshold does not depend on units."""
    pts = [tuple(p) for p in mesh.GetPointsAttr().Get()]
    counts = mesh.GetFaceVertexCountsAttr().Get()
    indices = mesh.GetFaceVertexIndicesAttr().Get()
    lo = [min(p[k] for p in pts) for k in range(3)]
    hi = [max(p[k] for p in pts) for k in range(3)]
    threshold = rel_area * sum((hi[k] - lo[k]) ** 2 for k in range(3))
    zero, start = 0, 0
    for count in counts:
        face = [pts[i] for i in indices[start : start + count]]
        start += count
        nx = ny = nz = 0.0
        for (x0, y0, z0), (x1, y1, z1) in zip(face, face[1:] + face[:1], strict=True):
            nx += (y0 - y1) * (z0 + z1)
            ny += (z0 - z1) * (x0 + x1)
            nz += (x0 - x1) * (y0 + y1)
        if 0.5 * math.sqrt(nx * nx + ny * ny + nz * nz) <= threshold:
            zero += 1
    return zero, len(counts)


def _fmt(extent) -> str:
    return "[" + ", ".join("(" + ", ".join(f"{c:.4g}" for c in v) + ")" for v in extent) + "]"


# ---------- physics ----------


@rule("RB.COL.001", "physics", ERROR, "Colliders exist: on the asset and under every rigid body")
def _colliders(ctx: Context) -> Iterator[Finding]:
    if not ctx.colliders and not ctx.rigid_bodies:
        root = ctx.stage.GetDefaultPrim()
        yield (str(root.GetPath()) if root else "/"), "asset has no colliders (CollisionAPI)"
        return
    for body in ctx.rigid_bodies:
        if not any(p.HasAPI(UsdPhysics.CollisionAPI) for p in ctx.subtree(body)):
            yield str(body.GetPath()), "rigid body has no collider on itself or below"


@rule("RB.007", "physics", WARNING, "Rigid bodies or their colliders specify mass or density")
def _mass(ctx: Context) -> Iterator[Finding]:
    for body in ctx.rigid_bodies:
        colliders = [p for p in ctx.subtree(body) if p.HasAPI(UsdPhysics.CollisionAPI)]
        if not _has_mass(body) and not any(_has_mass(c) for c in colliders):
            yield str(body.GetPath()), "no MassAPI with mass or density > 0"


@rule("RB.003", "physics", ERROR, "Rigid bodies are xformable prims")
def _body_xformable(ctx: Context) -> Iterator[Finding]:
    for body in ctx.rigid_bodies:
        if not body.IsA(UsdGeom.Xformable):
            yield str(body.GetPath()), f"RigidBodyAPI on a {body.GetTypeName() or 'typeless prim'}"


@rule("RB.005", "physics", ERROR, "Rigid bodies are not inside a scene-graph instance")
def _body_not_instanced(ctx: Context) -> Iterator[Finding]:
    for body in ctx.rigid_bodies:
        if body.IsInstanceProxy():
            yield str(body.GetPath()), "RigidBodyAPI on a prim inside an instance"


def _has_mass(prim: Usd.Prim) -> bool:
    if not prim.HasAPI(UsdPhysics.MassAPI):
        return False
    api = UsdPhysics.MassAPI(prim)
    return (api.GetMassAttr().Get() or 0) > 0 or (api.GetDensityAttr().Get() or 0) > 0


# ---------- semantics ----------


@rule("SL.001", "semantics", ERROR, "Every rendered gprim has a semantic label (own or inherited)")
def _labeled(ctx: Context) -> Iterator[Finding]:
    for prim in ctx.render_gprims:
        taxonomies = UsdSemantics.LabelsAPI.ComputeInheritedTaxonomies(prim)
        if not any(
            UsdSemantics.LabelsQuery(t, Usd.TimeCode.Default()).ComputeUniqueInheritedLabels(prim)
            for t in taxonomies
        ):
            yield str(prim.GetPath()), "no semantic label on the prim or its ancestors"


@rule("SL.003", "semantics", ERROR, "Labels use SemanticsLabelsAPI, not the legacy SemanticsAPI")
def _labels_api(ctx: Context) -> Iterator[Finding]:
    for prim in ctx.unique_prims:
        legacy = [s for s in prim.GetAppliedSchemas() if s.startswith("SemanticsAPI")]
        legacy += [n for n in prim.GetPropertyNames() if n.startswith("semantic:")][:1]
        if legacy:
            yield str(prim.GetPath()), f"legacy semantics: {', '.join(legacy)}"


@rule("SL.NV.002", "semantics", ERROR, "Semantic label attributes have no time samples")
def _labels_static(ctx: Context) -> Iterator[Finding]:
    for prim in ctx.unique_prims:
        for attr in prim.GetAttributes():
            name = attr.GetName()
            is_label = name.startswith("semantics:labels:") or name.startswith("semantic:")
            if is_label and attr.GetNumTimeSamples():
                yield str(attr.GetPath()), f"{attr.GetNumTimeSamples()} time samples"


# ---------- materials ----------


@rule("FT.MAT.001", "materials", ERROR, "Every rendered gprim resolves a bound material", "")
def _material_bound(ctx: Context) -> Iterator[Finding]:
    for prim in ctx.render_gprims:
        material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
        if material:
            continue
        uncovered = faces_without_subset_material(prim)
        if uncovered is None:
            yield str(prim.GetPath()), "no material bound (directly or inherited)"
        elif uncovered:
            yield (
                str(prim.GetPath()),
                f"{uncovered} faces not covered by a bound materialBind subset",
            )


def faces_without_subset_material(prim: Usd.Prim) -> int | None:
    """For a mesh with no binding of its own: faces left without a material by its
    `materialBind` GeomSubsets (0 = fully covered), or None when it has no such subsets."""
    if not prim.IsA(UsdGeom.Mesh):
        return None
    subsets = UsdShade.MaterialBindingAPI(prim).GetMaterialBindSubsets()
    if not subsets:
        return None
    covered: set[int] = set()
    for subset in subsets:
        material, _ = UsdShade.MaterialBindingAPI(subset.GetPrim()).ComputeBoundMaterial()
        if material and subset.GetElementTypeAttr().Get() == UsdGeom.Tokens.face:
            covered.update(subset.GetIndicesAttr().Get() or [])
    faces = len(UsdGeom.Mesh(prim).GetFaceVertexCountsAttr().Get() or [])
    return len(set(range(faces)) - covered)


# ---------- asset paths ----------

_ABSOLUTE = re.compile(r"^(?:[A-Za-z]:[\\/]|[\\/]|file:)")


@rule(
    "AA.001", "paths", ERROR, "Asset paths are relative or search paths, never absolute", "partial"
)
def _relative_paths(ctx: Context) -> Iterator[Finding]:
    for where, path in ctx.asset_paths:
        if _ABSOLUTE.match(path):
            yield where, f"absolute asset path @{path}@"


@rule("AA.003", "paths", WARNING, "Asset paths use forward slashes")
def _forward_slashes(ctx: Context) -> Iterator[Finding]:
    for where, path in ctx.asset_paths:
        if "\\" in path:
            yield where, f"backslash in asset path @{path}@"
