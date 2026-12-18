import json

import pytest
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

from pipeline.ingest.usd_stats import main, open_time_s, stage_stats, triangle_count


def _quad(stage, path):
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([(0, 0, 0), (10, 0, 0), (10, 10, 0), (0, 10, 0)])
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    return mesh


def _make_asset(path):
    """mm, Z-up: one plain quad, plus a 'bolt' class with a pentagon+triangle mesh,
    instanced twice."""
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 0.001)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    _quad(stage, "/World/Plate")

    bolt = stage.CreateClassPrim("/_class_bolt")
    mesh = UsdGeom.Mesh.Define(stage, "/_class_bolt/Geom")
    mesh.CreatePointsAttr([(0, 0, 0), (1, 0, 0), (1, 1, 0), (0.5, 2, 0), (0, 1, 0), (0, 0, 5)])
    mesh.CreateFaceVertexCountsAttr([5, 3])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3, 4, 0, 1, 5])
    assert bolt

    for i, x in enumerate((20.0, 40.0)):
        inst = UsdGeom.Xform.Define(stage, f"/World/Bolt_{i}")
        inst.AddTranslateOp().Set(Gf.Vec3d(x, 0, 0))
        inst.GetPrim().GetReferences().AddInternalReference("/_class_bolt")
        inst.GetPrim().SetInstanceable(True)

    UsdShade.Material.Define(stage, "/World/Looks/Steel")
    stage.GetRootLayer().Save()
    return path


@pytest.mark.parametrize("counts, tris", [([3], 1), ([4], 2), ([5, 3], 4), ([], 0), ([2, 1], 0)])
def test_triangle_count(counts, tris):
    assert triangle_count(counts) == tris


def test_stage_stats_counts_unique_vs_expanded(tmp_path):
    s = stage_stats(_make_asset(tmp_path / "asset.usda"))
    # unique: plate (2 tris) + bolt prototype once (3 + 1 tris)
    assert s["authored"]["meshes"] == 2
    assert s["authored"]["triangles"] == 6
    # expanded: plate + two bolt instances
    assert s["expanded"]["meshes"] == 3
    assert s["expanded"]["triangles"] == 2 + 2 * 4
    assert s["instances"] == 2
    assert s["prototypes"] == 1
    assert s["materials"] == 1


def test_stage_stats_units_axis_and_bbox(tmp_path):
    s = stage_stats(_make_asset(tmp_path / "asset.usda"))
    assert s["up_axis"] == "Z"
    assert s["meters_per_unit"] == pytest.approx(0.001)
    assert s["default_prim"] == "/World"
    # x: 0..41 mm (bolt at x=40, 1 mm wide); y: 0..10 mm; z: 0..5 mm
    assert s["bbox_size_m"] == pytest.approx([0.041, 0.010, 0.005])
    assert s["file_size_mb"] > 0
    assert s["layer_files"] == 1


def test_open_time_is_median_of_repeats(tmp_path):
    asset = _make_asset(tmp_path / "asset.usda")
    s = stage_stats(asset, open_repeat=3)
    assert s["open_repeat"] == 3 and s["open_s"] > 0
    with pytest.raises(ValueError):
        open_time_s(asset, 0)


def test_stage_stats_rejects_missing_file(tmp_path):
    with pytest.raises(FileNotFoundError):
        stage_stats(tmp_path / "missing.usda")


def test_cli_writes_json(tmp_path, capsys):
    asset = _make_asset(tmp_path / "asset.usda")
    out = tmp_path / "m.json"
    assert main([str(asset), "--json", str(out)]) == 0
    assert json.loads(out.read_text(encoding="utf-8"))["instances"] == 2
    assert '"instances": 2' in capsys.readouterr().out


def test_empty_layer_is_valid(tmp_path):
    layer = Sdf.Layer.CreateNew(str(tmp_path / "empty.usda"))
    layer.Save()
    s = stage_stats(tmp_path / "empty.usda")
    assert s["expanded"]["meshes"] == 0
    assert s["bbox_size_m"] == [0.0, 0.0, 0.0]
