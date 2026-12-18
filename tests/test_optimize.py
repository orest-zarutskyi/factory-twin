import json

import pytest
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

from pipeline.ingest.optimize import (
    drop_small_parts,
    fix_normals,
    main,
    merge_duplicate_sources,
    normalize_units,
    optimize,
)
from pipeline.ingest.usd_stats import stage_stats

CUBE_PTS = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)]
CUBE_FACES = [0, 1, 2, 3, 4, 5, 6, 7, 0, 1, 5, 4, 2, 3, 7, 6, 1, 2, 6, 5, 0, 3, 7, 4]


def _box(stage, path, size, normals=None):
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([Gf.Vec3f(*p) * size for p in CUBE_PTS])
    mesh.CreateFaceVertexCountsAttr([4] * 6)
    mesh.CreateFaceVertexIndicesAttr(CUBE_FACES)
    mesh.CreateExtentAttr([(0, 0, 0), (size, size, size)])
    if normals is not None:
        pv = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
            "normals", Sdf.ValueTypeNames.Normal3fArray, UsdGeom.Tokens.vertex
        )
        pv.Set(normals)
    return mesh


def _bind(stage, mesh, material_path, color):
    """Material inside the source, as the CAD converter writes it."""
    mat = UsdShade.Material.Define(stage, material_path)
    shader = UsdShade.Shader.Define(stage, f"{material_path}/PreviewSurface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(color)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)


def _instance(stage, path, source, translate):
    x = UsdGeom.Xform.Define(stage, path)
    x.AddTranslateOp().Set(Gf.Vec3d(*translate))
    x.GetPrim().GetReferences().AddInternalReference(source)
    x.GetPrim().SetInstanceable(True)


def make_cad_like(path):
    """Converter-shaped asset in mm, 10x too small: a 100 mm base box (matrix xform), two
    identical 'bolt' sources (one a mirrored copy), a tiny 'pin', and a mesh with bad normals."""
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 0.001)
    root = UsdGeom.Xform.Define(stage, "/asset")
    stage.SetDefaultPrim(root.GetPrim())

    stage.CreateClassPrim("/asset/Prototypes")
    for name in ("bolt", "bolt_MIR"):
        UsdGeom.Xform.Define(stage, f"/asset/Prototypes/{name}")
        mesh = _box(stage, f"/asset/Prototypes/{name}/Mesh", 5.0)
        _bind(stage, mesh, f"/asset/Prototypes/{name}/Looks/Steel", (0.7, 0.7, 0.7))
    UsdGeom.Xform.Define(stage, "/asset/Prototypes/pin")
    _box(stage, "/asset/Prototypes/pin/Mesh", 0.5)

    base = UsdGeom.Xform.Define(stage, "/asset/Montagem/Base")
    base.AddTransformOp().Set(Gf.Matrix4d().SetTranslate(Gf.Vec3d(10, 0, 0)))
    _box(stage, "/asset/Montagem/Base/Mesh", 100.0)
    _instance(stage, "/asset/Montagem/bolt_1", "/asset/Prototypes/bolt", (0, 0, 100))
    _instance(stage, "/asset/Montagem/bolt_2", "/asset/Prototypes/bolt", (20, 0, 100))
    _instance(stage, "/asset/Montagem/bolt_3", "/asset/Prototypes/bolt_MIR", (40, 0, 100))
    _instance(stage, "/asset/Montagem/pin_1", "/asset/Prototypes/pin", (60, 0, 100))
    _box(stage, "/asset/Montagem/Broken", 10.0, normals=[(0, 0, 1)] * 3)  # 3 != 8 points
    stage.GetRootLayer().Save()
    return path


@pytest.fixture
def asset(tmp_path):
    return make_cad_like(tmp_path / "asset.usda")


def test_normalize_units_bakes_scale_into_points_and_transforms(asset):
    stage = Usd.Stage.Open(str(asset))
    rep = normalize_units(stage, scale_fix=10)
    assert rep["factor"] == pytest.approx(0.01)
    assert UsdGeom.GetStageMetersPerUnit(stage) == 1.0
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    base = cache.ComputeWorldBound(stage.GetPrimAtPath("/asset/Montagem/Base"))
    rng = base.ComputeAlignedRange()
    # 100 mm box at x=10 mm, x10 -> 1 m box at x=0.1 m
    assert rng.GetMin()[0] == pytest.approx(0.1)
    assert rng.GetSize()[0] == pytest.approx(1.0)
    extent = UsdGeom.Mesh.Get(stage, "/asset/Montagem/Base/Mesh").GetExtentAttr().Get()
    assert extent[1][0] == pytest.approx(1.0)
    bolt = cache.ComputeWorldBound(stage.GetPrimAtPath("/asset/Montagem/bolt_2"))
    assert bolt.ComputeAlignedRange().GetMin()[0] == pytest.approx(0.2)


def test_normalize_units_rejects_y_up(asset):
    stage = Usd.Stage.Open(str(asset))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    with pytest.raises(ValueError, match="Z-up"):
        normalize_units(stage)


def test_merge_duplicate_sources(asset):
    stage = Usd.Stage.Open(str(asset))
    rep = merge_duplicate_sources(stage)
    assert rep["sources_in"] == 3 and rep["sources_out"] == 2
    assert rep["merged"] == [["/asset/Prototypes/bolt", "/asset/Prototypes/bolt_MIR"]]
    assert not stage.GetPrimAtPath("/asset/Prototypes/bolt_MIR")
    assert len(stage.GetPrototypes()) == 2
    # the moved instance still draws a bolt
    meshes = [
        p
        for p in Usd.PrimRange(
            stage.GetPrimAtPath("/asset/Montagem/bolt_3"), Usd.TraverseInstanceProxies()
        )
        if p.IsA(UsdGeom.Mesh)
    ]
    assert len(meshes) == 1


def test_merge_keeps_sources_with_different_material(asset):
    stage = Usd.Stage.Open(str(asset))
    shader = UsdShade.Shader.Get(stage, "/asset/Prototypes/bolt_MIR/Looks/Steel/PreviewSurface")
    shader.GetInput("diffuseColor").Set((0.1, 0.1, 0.1))
    assert merge_duplicate_sources(stage)["merged"] == []


def test_drop_small_parts_deactivates_only_parts_below_threshold(asset):
    stage = Usd.Stage.Open(str(asset))
    normalize_units(stage, scale_fix=10)  # pin: 5 mm, bolt: 50 mm, broken: 100 mm
    rep = drop_small_parts(stage, 0.01)
    assert rep["dropped_paths"] == ["/asset/Montagem/pin_1"]
    assert rep["dropped_triangles"] == 12
    assert rep["smallest_part_m"] == pytest.approx(0.005)
    assert not stage.GetPrimAtPath("/asset/Montagem/pin_1").IsActive()
    assert drop_small_parts(stage, 0.0)["dropped"] == 0


def test_fix_normals_removes_only_broken_normals(asset):
    stage = Usd.Stage.Open(str(asset))
    rep = fix_normals(stage)
    assert rep["problems"] == {"/asset/Montagem/Broken": "count"}
    broken = stage.GetPrimAtPath("/asset/Montagem/Broken")
    assert not broken.HasProperty("primvars:normals")
    assert rep["meshes_checked"] == 5


def test_fix_normals_detects_zero_length(tmp_path):
    stage = Usd.Stage.CreateInMemory()
    _box(stage, "/m", 1.0, normals=[(0, 0, 1)] * 7 + [(0, 0, 0)])
    assert fix_normals(stage)["problems"] == {"/m": "zero"}


def test_optimize_writes_new_file_and_keeps_source(asset, tmp_path):
    dst = tmp_path / "out" / "asset_opt.usda"
    rep = optimize(asset, dst, scale_fix=10, min_part_size_m=0.01)
    assert rep["instancing"]["sources_out"] == 2 and rep["small_parts"]["dropped"] == 1
    after, before = stage_stats(dst), stage_stats(asset)
    assert before["meters_per_unit"] == pytest.approx(0.001)
    assert after["meters_per_unit"] == 1.0
    # base spans x 0.1..1.1 m, bolt_1 starts at x = 0
    assert after["bbox_size_m"][0] == pytest.approx(1.1)
    assert after["prototypes"] == 1  # pin dropped, bolts merged
    with pytest.raises(ValueError, match="differ"):
        optimize(asset, asset)


def test_cli_writes_report(asset, tmp_path, capsys):
    out = tmp_path / "r.json"
    assert (
        main([str(asset), str(tmp_path / "o.usda"), "--scale-fix", "10", "--json", str(out)]) == 0
    )
    data = json.loads(out.read_text(encoding="utf-8"))
    assert set(data) == {"report", "before", "after"}
    assert "prototypes 3 -> 2" in capsys.readouterr().out
