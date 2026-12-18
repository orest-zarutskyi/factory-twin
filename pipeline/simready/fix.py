"""SimReady fixer: add what the validator reports missing, driven by a per-asset profile.

What it adds (only where missing, existing authoring is kept):
- kilogramsPerUnit = 1 when the stage ends up with physics (UN.003);
- colliders on rendered meshes: convex decomposition under a rigid body (dynamic parts),
  triangle mesh (approximation "none") for a static asset (RB.COL.001);
- a rigid body on the default prim for a dynamic profile;
- mass on every rigid body without one: sum of density x mesh volume below it (RB.007);
- class labels from a name map (SL.001);
- physics materials (friction, restitution, density) bound with purpose "physics";
- a fallback material for rendered gprims with none, from their displayColor (FT.MAT.001).

Units (UN.*), geometry (VG.*) and paths (AA.*) are not changed here: units are fixed by
pipeline.ingest.optimize, and geometry or path defects need a decision by a person.

Edits on a prim inside an instance go to its source prim (the internal reference target),
so every instance of that part gets them; per-part data (labels, physics material) goes on
the nearest prim outside the instance.
"""

from __future__ import annotations

import re
import tomllib
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdSemantics, UsdShade

from pipeline.ingest.optimize import internal_ref
from pipeline.simready.rules import Context, faces_without_subset_material

STATIC, DYNAMIC = "static", "dynamic"
# material binding purpose read by PhysX (material:binding:physics)
PHYSICS_PURPOSE = "physics"


@dataclass(frozen=True)
class PhysicsMaterial:
    name: str
    density: float  # kg/m^3
    static_friction: float
    dynamic_friction: float
    restitution: float


@dataclass(frozen=True)
class PartRule:
    pattern: re.Pattern[str]
    label: str
    material: str


@dataclass(frozen=True)
class Profile:
    body: str
    default_label: str
    default_material: str
    materials: dict[str, PhysicsMaterial]
    parts: list[PartRule] = field(default_factory=list)
    taxonomy: str = "class"


def load_profile(path: str | Path) -> Profile:
    """Read a TOML profile; raises ValueError on unknown materials or a bad body type."""
    data = tomllib.loads(Path(path).read_text(encoding="utf-8"))
    materials = {
        name: PhysicsMaterial(
            name,
            float(m["density"]),
            float(m.get("static_friction", 0.5)),
            float(m.get("dynamic_friction", 0.5)),
            float(m.get("restitution", 0.0)),
        )
        for name, m in data.get("materials", {}).items()
    }
    parts = [
        PartRule(re.compile(p["match"], re.IGNORECASE), p["label"], p["material"])
        for p in data.get("parts", [])
    ]
    profile = Profile(
        body=data.get("body", STATIC),
        default_label=data["default_label"],
        default_material=data["default_material"],
        materials=materials,
        parts=parts,
        taxonomy=data.get("taxonomy", "class"),
    )
    if profile.body not in (STATIC, DYNAMIC):
        raise ValueError(f"body must be '{STATIC}' or '{DYNAMIC}', not '{profile.body}'")
    used = {profile.default_material} | {p.material for p in parts}
    missing = sorted(used - set(materials))
    if missing:
        raise ValueError(f"materials used but not defined: {', '.join(missing)}")
    for name, m in materials.items():
        if m.density <= 0:
            raise ValueError(f"material {name}: density must be > 0")
    return profile


# ---------- instance helpers ----------


def outside_instance(prim: Usd.Prim) -> Usd.Prim:
    """The prim itself, or its nearest ancestor that is not an instance proxy (editable)."""
    while prim.IsInstanceProxy():
        prim = prim.GetParent()
    return prim


def source_prim(prim: Usd.Prim) -> tuple[Usd.Prim | None, Sdf.Path | None]:
    """Where to author an edit for `prim`: itself, or for an instance proxy the matching prim
    under the instance's internal reference target. Returns (prim, prototype root or None)."""
    if not prim.IsInstanceProxy():
        return prim, None
    instance = outside_instance(prim)
    target = internal_ref(instance)
    if target is None:
        return None, None
    src = prim.GetStage().GetPrimAtPath(
        target.AppendPath(prim.GetPath().MakeRelativePath(instance.GetPath()))
    )
    if not src:
        return None, None
    if src.IsInstanceProxy():  # nested instance inside the source
        inner, root = source_prim(src)
        return inner, root
    return src, target


# ---------- classification and volume ----------


def classify(prim: Usd.Prim, profile: Profile, stop: Usd.Prim) -> tuple[Usd.Prim, PartRule | None]:
    """Nearest ancestor-or-self (up to `stop`) whose name matches a part rule, first rule
    winning on one name; (the gprim, None) when nothing matches."""
    node = prim
    while node and not node.IsPseudoRoot():
        for part in profile.parts:
            if part.pattern.search(node.GetName()):
                return node, part
        if node == stop:
            break
        node = node.GetParent()
    return prim, None


def mesh_volume(mesh: UsdGeom.Mesh) -> float:
    """Signed volume in local units^3 (divergence theorem over a fan triangulation).
    Exact for a closed surface even if its vertices are not welded."""
    pts = [tuple(p) for p in mesh.GetPointsAttr().Get() or []]
    counts = mesh.GetFaceVertexCountsAttr().Get() or []
    indices = mesh.GetFaceVertexIndicesAttr().Get() or []
    volume, start = 0.0, 0
    for count in counts:
        face = indices[start : start + count]
        start += count
        x0, y0, z0 = pts[face[0]]
        for k in range(1, count - 1):
            x1, y1, z1 = pts[face[k]]
            x2, y2, z2 = pts[face[k + 1]]
            volume += x0 * (y1 * z2 - z1 * y2) + y0 * (z1 * x2 - x1 * z2) + z0 * (x1 * y2 - y1 * x2)
    return volume / 6.0


# ---------- authoring ----------


def _physics_material(stage: Usd.Stage, root: Sdf.Path, m: PhysicsMaterial) -> UsdShade.Material:
    path = root.AppendPath(f"PhysicsMaterials/{m.name}")
    if not stage.GetPrimAtPath(path.GetParentPath()):
        UsdGeom.Scope.Define(stage, path.GetParentPath())
    material = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    api.CreateDensityAttr(m.density)
    api.CreateStaticFrictionAttr(m.static_friction)
    api.CreateDynamicFrictionAttr(m.dynamic_friction)
    api.CreateRestitutionAttr(m.restitution)
    return material


def _fallback_material(stage: Usd.Stage, root: Sdf.Path, gprim: Usd.Prim) -> UsdShade.Material:
    colors = UsdGeom.Gprim(gprim).GetDisplayColorAttr().Get()
    color = Gf.Vec3f(colors[0]) if colors else Gf.Vec3f(0.5)
    hexcode = "".join(f"{round(min(max(c, 0.0), 1.0) * 255):02X}" for c in color)
    path = root.AppendPath(f"Looks/FT_Color_{hexcode}")
    if stage.GetPrimAtPath(path):
        return UsdShade.Material(stage.GetPrimAtPath(path))
    if not stage.GetPrimAtPath(path.GetParentPath()):
        UsdGeom.Scope.Define(stage, path.GetParentPath())
    material = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path.AppendChild("PreviewSurface"))
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(color)
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.5)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return material


def has_physics_material(prim: Usd.Prim) -> bool:
    """True when the material resolved for purpose "physics" carries PhysicsMaterialAPI.
    The lookup falls back to all-purpose (render) bindings, which PhysX ignores."""
    material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial(PHYSICS_PURPOSE)
    return bool(material) and material.GetPrim().HasAPI(UsdPhysics.MaterialAPI)


def _has_label(prim: Usd.Prim, taxonomy: str) -> bool:
    query = UsdSemantics.LabelsQuery(taxonomy, Usd.TimeCode.Default())
    return bool(query.ComputeUniqueInheritedLabels(prim))


def fix_stage(stage: Usd.Stage, profile: Profile) -> dict[str, object]:
    """Apply the fixes to an open stage in place and return a summary of what changed."""
    root = stage.GetDefaultPrim()
    if not root:
        raise ValueError("stage has no default prim (HI.004): cannot place new prims")
    root_path = root.GetPath()
    ctx = Context(stage)
    mpu = UsdGeom.GetStageMetersPerUnit(stage)
    xform_cache = UsdGeom.XformCache()
    summary: dict[str, object] = {"profile_body": profile.body}

    # per drawn gprim: where per-part data goes, its label rule and its physics material
    # Authoring inside prototypes recomposes the instances and expires proxy handles, so
    # per-gprim data is keyed by path, sources are resolved before authoring, and every
    # pass over drawn prims starts from a fresh Context.
    parts = {}
    for gprim in ctx.render_gprims:
        matched, rule = classify(gprim, profile, root)
        parts[gprim.GetPath()] = (
            outside_instance(matched).GetPath(),
            rule.label if rule else profile.default_label,
            profile.materials[rule.material if rule else profile.default_material],
        )

    # rigid body for a dynamic asset without one
    bodies = list(ctx.rigid_bodies)
    if profile.body == DYNAMIC and not bodies:
        UsdPhysics.RigidBodyAPI.Apply(root)
        bodies = [root]
        summary["rigid_body_added"] = str(root_path)

    # colliders
    need = []
    body_paths = [b.GetPath() for b in bodies]
    has_collider = {
        b.GetPath(): any(p.HasAPI(UsdPhysics.CollisionAPI) for p in ctx.subtree(b)) for b in bodies
    }
    no_colliders = not ctx.colliders
    for gprim in ctx.render_gprims:
        if not gprim.IsA(UsdGeom.Mesh) or gprim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        body = next((b for b in body_paths if gprim.GetPath().HasPrefix(b)), None)
        if (body is None and no_colliders and profile.body == STATIC) or (
            body is not None and not has_collider[body]
        ):
            need.append((gprim, DYNAMIC if body is not None else STATIC))
    sources: dict[Sdf.Path, str] = {}
    skipped = 0
    for gprim, kind in need:
        src, _ = source_prim(gprim)
        if src is None:
            skipped += 1
        else:
            sources.setdefault(src.GetPath(), kind)
    for path, kind in sources.items():
        src = stage.GetPrimAtPath(path)
        UsdPhysics.CollisionAPI.Apply(src)
        approximation = "convexDecomposition" if kind == DYNAMIC else "none"
        UsdPhysics.MeshCollisionAPI.Apply(src).CreateApproximationAttr(approximation)
    added = set(sources)
    summary["colliders"] = {
        "sources": len(added),
        "drawn": len(need) - skipped,
        "unreachable": skipped,
    }
    ctx = Context(stage)

    if (added or ctx.has_physics) and not UsdPhysics.StageHasAuthoredKilogramsPerUnit(stage):
        UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
        summary["kilograms_per_unit_set"] = True

    # labels
    labeled: dict[Sdf.Path, str] = {}
    conflicts = 0
    for gprim in ctx.render_gprims:
        if _has_label(gprim, profile.taxonomy):
            continue
        target, label, _ = parts[gprim.GetPath()]
        if target in labeled:
            conflicts += labeled[target] != label
            continue
        labeled[target] = label
    for target, label in labeled.items():
        prim = stage.GetPrimAtPath(target)
        UsdSemantics.LabelsAPI.Apply(prim, profile.taxonomy).CreateLabelsAttr([label])
    ctx = Context(stage)
    summary["labels"] = {
        "prims": len(labeled),
        "by_label": dict(sorted(Counter(labeled.values()).items())),
        "conflicts": conflicts,
    }

    # physics materials on colliding parts
    to_bind: dict[Sdf.Path, PhysicsMaterial] = {}
    for gprim in ctx.render_gprims:
        if not gprim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        target, _, pmat = parts[gprim.GetPath()]
        if not has_physics_material(gprim):
            to_bind.setdefault(target, pmat)
    created: dict[str, UsdShade.Material] = {}
    for target, pmat in to_bind.items():
        if pmat.name not in created:
            created[pmat.name] = _physics_material(stage, root_path, pmat)
        UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(target)).Bind(
            created[pmat.name], UsdShade.Tokens.strongerThanDescendants, PHYSICS_PURPOSE
        )
    summary["physics_materials"] = {"created": sorted(created), "bound_prims": len(to_bind)}
    ctx = Context(stage)

    # mass: density x volume of every drawn mesh, per material and per rigid body
    volumes: dict[Sdf.Path, float] = {}
    by_material: dict[str, float] = defaultdict(float)
    by_body: dict[Sdf.Path, float] = defaultdict(float)
    for gprim in ctx.render_gprims:
        if not gprim.IsA(UsdGeom.Mesh):
            continue
        key = gprim.GetPrimInPrototype().GetPath() if gprim.IsInstanceProxy() else gprim.GetPath()
        if key not in volumes:
            volumes[key] = mesh_volume(UsdGeom.Mesh(gprim))
        scale = abs(
            xform_cache.GetLocalToWorldTransform(gprim).ExtractRotationMatrix().GetDeterminant()
        )
        kg = abs(volumes[key]) * scale * mpu**3 * parts[gprim.GetPath()][2].density
        by_material[parts[gprim.GetPath()][2].name] += kg
        body = next((b for b in body_paths if gprim.GetPath().HasPrefix(b)), None)
        if body is not None:
            by_body[body] += kg
    masses = {}
    for body in bodies:
        api = UsdPhysics.MassAPI(body)
        if body.HasAPI(UsdPhysics.MassAPI) and (
            (api.GetMassAttr().Get() or 0) > 0 or (api.GetDensityAttr().Get() or 0) > 0
        ):
            continue
        mass = by_body.get(body.GetPath(), 0.0)
        if mass > 0:
            UsdPhysics.MassAPI.Apply(body).CreateMassAttr(mass)
            masses[str(body.GetPath())] = round(mass, 3)
    summary["mass"] = {
        "estimated_kg": round(sum(by_material.values()), 2),
        "by_material_kg": {k: round(v, 2) for k, v in sorted(by_material.items())},
        "set_on_bodies": masses,
    }

    # fallback render materials
    unbound: dict[Sdf.Path, Sdf.Path] = {}
    for gprim in ctx.render_gprims:
        if UsdShade.MaterialBindingAPI(gprim).ComputeBoundMaterial()[0]:
            continue
        if faces_without_subset_material(gprim) == 0:
            continue
        src, proto_root = source_prim(gprim)
        if src is not None:
            unbound.setdefault(src.GetPath(), proto_root or root_path)
    for path, looks_root in unbound.items():
        src = stage.GetPrimAtPath(path)
        UsdShade.MaterialBindingAPI.Apply(src).Bind(_fallback_material(stage, looks_root, src))
    summary["render_materials_bound"] = len(unbound)
    return summary


def fix(src: str | Path, dst: str | Path, profile: Profile) -> dict[str, object]:
    """Copy `src` to a new file `dst`, fix it there and save; the source is never touched."""
    src, dst = Path(src), Path(dst)
    if src.resolve() == dst.resolve():
        raise ValueError("output must differ from the input")
    source = Usd.Stage.Open(str(src))
    if source is None:
        raise ValueError(f"cannot open {src}")
    if source.GetRootLayer().subLayerPaths:
        raise ValueError("assets with sublayers are not supported: flatten them first")
    dst.parent.mkdir(parents=True, exist_ok=True)
    layer = Sdf.Layer.CreateNew(str(dst))
    layer.TransferContent(source.GetRootLayer())
    stage = Usd.Stage.Open(layer)
    summary = fix_stage(stage, profile)
    layer.Save()
    return summary
