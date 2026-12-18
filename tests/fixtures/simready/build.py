"""Build the SimReady validator fixtures: one asset that passes every rule (good.usda)
and, per rule, a copy with exactly one defect (<RULE_ID with _ for .>.usda).

    python -m tests.fixtures.simready.build

The .usda files are committed; tests/test_simready_validate.py checks they match this script.
"""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdSemantics, UsdShade

HERE = Path(__file__).resolve().parent

# Unit cube faces (outward), as indices into CUBE_POINTS, with their normals.
CUBE_POINTS = [(x, y, z) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]
CUBE_FACES = [
    ([0, 1, 3, 2], (-1, 0, 0)),
    ([4, 6, 7, 5], (1, 0, 0)),
    ([0, 4, 5, 1], (0, -1, 0)),
    ([2, 3, 7, 6], (0, 1, 0)),
    ([0, 2, 6, 4], (0, 0, -1)),
    ([1, 5, 7, 3], (0, 0, 1)),
]


def define_box(stage: Usd.Stage, path: str, half: float) -> UsdGeom.Mesh:
    mesh = UsdGeom.Mesh.Define(stage, path)
    points = [Gf.Vec3f(*(half * c for c in p)) for p in CUBE_POINTS]
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr([len(f) for f, _ in CUBE_FACES])
    mesh.CreateFaceVertexIndicesAttr([i for f, _ in CUBE_FACES for i in f])
    mesh.CreateNormalsAttr([Gf.Vec3f(*n) for f, n in CUBE_FACES for _ in f])
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateExtentAttr(UsdGeom.Mesh.ComputeExtent(points))
    return mesh


def define_material(stage: Usd.Stage, path: str, color: tuple[float, float, float]):
    material = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f"{path}/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(1.0)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return material


def bind(prim: Usd.Prim, material: UsdShade.Material) -> None:
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)


def build_good(stage: Usd.Stage) -> None:
    """A 10 cm steel box (rigid body with collider and mass) carrying one instanced bolt."""
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)

    asset = UsdGeom.Xform.Define(stage, "/Asset").GetPrim()
    stage.SetDefaultPrim(asset)
    Usd.ModelAPI(asset).SetKind("component")
    UsdSemantics.LabelsAPI.Apply(asset, "class").CreateLabelsAttr(["transformer"])

    UsdGeom.Scope.Define(stage, "/Asset/Looks")
    steel = define_material(stage, "/Asset/Looks/Steel", (0.6, 0.6, 0.62))

    body = UsdGeom.Xform.Define(stage, "/Asset/Body").GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(body)
    UsdPhysics.MassAPI.Apply(body).CreateMassAttr(2.0)
    visual = define_box(stage, "/Asset/Body/Visual", 0.05).GetPrim()
    UsdPhysics.CollisionAPI.Apply(visual)
    bind(visual, steel)

    stage.CreateClassPrim("/Prototypes")
    UsdGeom.Xform.Define(stage, "/Prototypes/bolt")
    UsdGeom.Scope.Define(stage, "/Prototypes/bolt/Looks")
    zinc = define_material(stage, "/Prototypes/bolt/Looks/Zinc", (0.75, 0.75, 0.7))
    bind(define_box(stage, "/Prototypes/bolt/Geom", 0.008).GetPrim(), zinc)

    bolt = UsdGeom.Xform.Define(stage, "/Asset/Body/Bolt_1")
    bolt.AddTranslateOp().Set(Gf.Vec3d(0.03, 0.0, 0.058))
    bolt.GetPrim().GetReferences().AddInternalReference("/Prototypes/bolt")
    bolt.GetPrim().SetInstanceable(True)


def _visual(stage: Usd.Stage) -> UsdGeom.Mesh:
    return UsdGeom.Mesh(stage.GetPrimAtPath("/Asset/Body/Visual"))


def _stale_extent(stage: Usd.Stage) -> None:
    _visual(stage).GetExtentAttr().Set([Gf.Vec3f(-0.025), Gf.Vec3f(0.025)])


def _index_out_of_range(stage: Usd.Stage) -> None:
    attr = _visual(stage).GetFaceVertexIndicesAttr()
    indices = list(attr.Get())
    indices[0] = 99
    attr.Set(indices)


def _degenerate_face(stage: Usd.Stage) -> None:
    mesh = _visual(stage)
    mesh.GetFaceVertexCountsAttr().Set(list(mesh.GetFaceVertexCountsAttr().Get()) + [3])
    mesh.GetFaceVertexIndicesAttr().Set(list(mesh.GetFaceVertexIndicesAttr().Get()) + [0, 0, 1])
    normals = list(mesh.GetNormalsAttr().Get()) + [Gf.Vec3f(-1, 0, 0)] * 3
    mesh.GetNormalsAttr().Set(normals)


def _zero_normal(stage: Usd.Stage) -> None:
    attr = _visual(stage).GetNormalsAttr()
    normals = list(attr.Get())
    normals[0] = Gf.Vec3f(0)
    attr.Set(normals)


def _no_collider(stage: Usd.Stage) -> None:
    _visual(stage).GetPrim().RemoveAPI(UsdPhysics.CollisionAPI)


def _no_mass(stage: Usd.Stage) -> None:
    body = stage.GetPrimAtPath("/Asset/Body")
    body.RemoveAPI(UsdPhysics.MassAPI)
    body.RemoveProperty("physics:mass")


def _body_not_xformable(stage: Usd.Stage) -> None:
    stage.GetPrimAtPath("/Asset/Body").SetTypeName("Scope")


def _body_in_instance(stage: Usd.Stage) -> None:
    geom = stage.GetPrimAtPath("/Prototypes/bolt/Geom")
    UsdPhysics.RigidBodyAPI.Apply(geom)
    UsdPhysics.CollisionAPI.Apply(geom)
    UsdPhysics.MassAPI.Apply(geom).CreateMassAttr(0.02)


def _no_label(stage: Usd.Stage) -> None:
    asset = stage.GetPrimAtPath("/Asset")
    asset.RemoveAPI(UsdSemantics.LabelsAPI, "class")
    asset.RemoveProperty("semantics:labels:class")


def _legacy_semantics(stage: Usd.Stage) -> None:
    body = stage.GetPrimAtPath("/Asset/Body")
    body.AddAppliedSchema("SemanticsAPI:Semantics")
    body.CreateAttribute("semantic:Semantics:params:semanticType", Sdf.ValueTypeNames.Token).Set(
        "class"
    )
    body.CreateAttribute("semantic:Semantics:params:semanticData", Sdf.ValueTypeNames.String).Set(
        "body"
    )


def _animated_label(stage: Usd.Stage) -> None:
    attr = stage.GetPrimAtPath("/Asset").GetAttribute("semantics:labels:class")
    attr.Set(["transformer"], Usd.TimeCode(1.0))


def _unbound(stage: Usd.Stage) -> None:
    UsdShade.MaterialBindingAPI(_visual(stage).GetPrim()).UnbindAllBindings()


def _texture(stage: Usd.Stage, file: str) -> None:
    texture = UsdShade.Shader.Define(stage, "/Asset/Looks/Steel/Albedo")
    texture.CreateIdAttr("UsdUVTexture")
    texture.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(file)


MUTATIONS: dict[str, Callable[[Usd.Stage], None]] = {
    "UN.001": lambda s: s.ClearMetadata(UsdGeom.Tokens.upAxis),
    "UN.006": lambda s: UsdGeom.SetStageUpAxis(s, UsdGeom.Tokens.y),
    "UN.002": lambda s: s.ClearMetadata(UsdGeom.Tokens.metersPerUnit),
    "UN.007": lambda s: UsdGeom.SetStageMetersPerUnit(s, 0.01),
    "UN.003": lambda s: s.ClearMetadata(UsdPhysics.Tokens.kilogramsPerUnit),
    "HI.004": lambda s: s.ClearDefaultPrim(),
    "HI.001": lambda s: UsdGeom.Xform.Define(s, "/Extra"),
    "HI.003": lambda s: s.GetPrimAtPath("/Asset").SetTypeName("Scope"),
    "VG.002": _stale_extent,
    "VG.014": _index_out_of_range,
    "VG.019": _degenerate_face,
    "VG.028": _zero_normal,
    "RB.COL.001": _no_collider,
    "RB.007": _no_mass,
    "RB.003": _body_not_xformable,
    "RB.005": _body_in_instance,
    "SL.001": _no_label,
    "SL.003": _legacy_semantics,
    "SL.NV.002": _animated_label,
    "FT.MAT.001": _unbound,
    "AA.001": lambda s: _texture(s, "D:/textures/steel.png"),
    "AA.003": lambda s: _texture(s, "./textures\\steel.png"),
}


def fixture_name(rule_id: str) -> str:
    return rule_id.replace(".", "_") + ".usda"


def write(path: Path, mutation: Callable[[Usd.Stage], None] | None = None) -> Path:
    path.unlink(missing_ok=True)
    stage = Usd.Stage.CreateNew(str(path))
    build_good(stage)
    if mutation:
        mutation(stage)
    stage.GetRootLayer().Save()
    return path


def build_all(out_dir: Path = HERE) -> dict[str, Path]:
    """Write good.usda and one broken fixture per rule; returns {rule ID or 'good': path}."""
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = {"good": write(out_dir / "good.usda")}
    for rule_id, mutation in MUTATIONS.items():
        paths[rule_id] = write(out_dir / fixture_name(rule_id), mutation)
    return paths


if __name__ == "__main__":
    for name, p in build_all().items():
        print(f"{name:<11} {p.name}")
