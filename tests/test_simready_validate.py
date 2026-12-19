import json

import pytest
from pxr import Gf, Usd, UsdGeom

from pipeline.simready.rules import RULES, Context, topology_problem, zero_area_faces
from pipeline.simready.validate import main, select_rules, validate
from tests.fixtures.simready.build import HERE, MUTATIONS, build_all, define_box, fixture_name


def issue_rules(report):
    return {i["rule"] for i in report["issues"]}


def test_at_least_ten_rules_each_with_a_fixture():
    assert len(RULES) >= 10
    assert set(MUTATIONS) == set(RULES)
    for rule_id in RULES:
        assert (HERE / fixture_name(rule_id)).is_file(), rule_id


def test_good_fixture_passes_every_rule():
    report = validate(HERE / "good.usda")
    assert report["passed"]
    assert report["issues"] == []
    assert report["summary"]["rules"] == len(RULES)


@pytest.mark.parametrize("rule_id", list(RULES))
def test_broken_fixture_trips_only_its_rule(rule_id):
    report = validate(HERE / fixture_name(rule_id))
    assert issue_rules(report) == {rule_id}
    assert report["passed"] == (RULES[rule_id].severity != "error")


def test_committed_fixtures_match_the_builder(tmp_path):
    for name, built in build_all(tmp_path).items():
        committed = HERE / built.name
        assert committed.read_text().splitlines() == built.read_text().splitlines(), name


def test_rule_subset_and_unknown_rule():
    report = validate(HERE / "UN_001.usda", ["UN.001", "VG.002"])
    assert [r["id"] for r in report["rules"]] == ["UN.001", "VG.002"]
    assert report["summary"]["rules_failed"] == ["UN.001"]
    with pytest.raises(ValueError, match="NOPE"):
        select_rules(["NOPE"])


def test_missing_file():
    with pytest.raises(FileNotFoundError):
        validate("does/not/exist.usda")


def _ctx_with_box():
    stage = Usd.Stage.CreateInMemory()
    mesh = define_box(stage, "/Box", 1.0)
    return stage, mesh


def test_extent_not_authored_is_reported():
    stage, mesh = _ctx_with_box()
    mesh.GetExtentAttr().Clear()
    found = list(RULES["VG.002"].check(Context(stage)))
    assert found == [("/Box", "extent is not authored")]


def test_topology_problems():
    _, mesh = _ctx_with_box()
    assert topology_problem(mesh) is None
    mesh.GetFaceVertexCountsAttr().Set([4, 4, 4, 4, 4, 2, 2])
    assert "fewer than 3" in topology_problem(mesh)
    mesh.GetFaceVertexCountsAttr().Set([4, 4, 4, 4, 4])
    assert "sum to 20" in topology_problem(mesh)
    mesh.GetPointsAttr().Set([])
    assert topology_problem(mesh) == "mesh has no points"


def test_zero_area_faces_ignores_units_and_duplicate_vertices():
    _, mesh = _ctx_with_box()
    assert zero_area_faces(mesh) == (0, 6)
    # a quad with one repeated vertex is still a triangle with area
    mesh.GetFaceVertexIndicesAttr().Set(
        [0, 1, 3, 3] + list(mesh.GetFaceVertexIndicesAttr().Get())[4:]
    )
    assert zero_area_faces(mesh) == (0, 6)
    # the same box 1000x smaller (mm-sized) has no false positives
    mesh.GetPointsAttr().Set([p * 1e-3 for p in mesh.GetPointsAttr().Get()])
    assert zero_area_faces(mesh) == (0, 6)
    mesh.GetFaceVertexIndicesAttr().Set(
        [0, 0, 1, 1] + list(mesh.GetFaceVertexIndicesAttr().Get())[4:]
    )
    assert zero_area_faces(mesh) == (1, 6)


def test_default_prim_pointing_nowhere():
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.Xform.Define(stage, "/A")
    stage.GetRootLayer().defaultPrim = "Missing"
    assert list(RULES["HI.004"].check(Context(stage))) == [
        ("/", "defaultPrim 'Missing' does not exist")
    ]


def test_absolute_sublayer_is_reported(tmp_path):
    path = tmp_path / "asset.usda"
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.Xform.Define(stage, "/A")
    stage.GetRootLayer().subLayerPaths.append("C:\\lib\\base.usda")
    found = {r: list(RULES[r].check(Context(stage))) for r in ("AA.001", "AA.003")}
    assert found["AA.001"][0][0] == "asset.usda: subLayers"
    assert len(found["AA.003"]) == 1


def test_asset_with_no_physics_needs_colliders():
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.Xform.Define(stage, "/A")
    stage.SetDefaultPrim(stage.GetPrimAtPath("/A"))
    UsdGeom.Xform(stage.GetPrimAtPath("/A")).AddTranslateOp().Set(Gf.Vec3d(1, 0, 0))
    assert list(RULES["RB.COL.001"].check(Context(stage))) == [
        ("/A", "asset has no colliders (CollisionAPI)")
    ]
    assert list(RULES["UN.003"].check(Context(stage))) == []


def test_cli_exit_codes_and_json(tmp_path, capsys):
    out = tmp_path / "r" / "report.json"
    assert main([str(HERE / "good.usda"), "--json", str(out)]) == 0
    assert json.loads(out.read_text())["passed"] is True
    assert main([str(HERE / "VG_002.usda")]) == 0  # warnings only
    assert main([str(HERE / "UN_007.usda")]) == 1
    printed = capsys.readouterr().out
    assert "FAIL  UN.007" in printed and "metersPerUnit is 0.01" in printed


def test_cli_list_and_usage_errors(capsys):
    assert main(["--list"]) == 0
    assert "| RB.COL.001 |" in capsys.readouterr().out
    with pytest.raises(SystemExit) as exc:
        main([])
    assert exc.value.code == 2
    with pytest.raises(SystemExit):
        main([str(HERE / "good.usda"), "--rules", "NOPE"])


def test_asset_paths_inside_variants(tmp_path):
    """Variant set paths (/Prim{set=}) have no prim spec: walking them must not crash, and
    references inside each variant are still collected (AA.001 sees them)."""
    stage = Usd.Stage.CreateNew(str(tmp_path / "v.usda"))
    vset = stage.DefinePrim("/A", "Xform").GetVariantSets().AddVariantSet("m")
    for name, ref in (("x", "./x.usda"), ("y", "/abs/y.usda")):
        vset.AddVariant(name)
        vset.SetVariantSelection(name)
        with vset.GetVariantEditContext():
            stage.DefinePrim("/A/R").GetReferences().AddReference(ref)
    vset.SetVariantSelection("x")
    stage.GetRootLayer().Save()
    paths = sorted(p for _, p in Context(stage).asset_paths)
    assert paths == ["./x.usda", "/abs/y.usda"]
