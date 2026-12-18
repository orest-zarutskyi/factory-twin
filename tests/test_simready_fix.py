import json
import shutil
from dataclasses import replace

import pytest
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdSemantics, UsdShade

from pipeline.simready.fix import (
    DYNAMIC,
    PHYSICS_PURPOSE,
    fix,
    has_physics_material,
    load_profile,
    mesh_volume,
    source_prim,
)
from pipeline.simready.rules import RULES, Context
from pipeline.simready.validate import main, validate
from tests.fixtures.simready.build import HERE, build_good, define_box, fixture_name

PROFILE = load_profile(HERE / "profile.toml")
BOX_KG = 0.1**3 * 7850  # 10 cm steel box
BOLT_KG = 0.016**3 * 7140  # 16 mm zinc bolt
FIXABLE = ["UN.003", "RB.COL.001", "RB.007", "SL.001", "FT.MAT.001"]


def label_of(prim):
    query = UsdSemantics.LabelsQuery("class", Usd.TimeCode.Default())
    return sorted(query.ComputeUniqueInheritedLabels(prim))


@pytest.mark.parametrize("rule_id", FIXABLE)
def test_fixed_fixture_passes_every_rule(rule_id, tmp_path):
    src = HERE / fixture_name(rule_id)
    before = src.read_text()
    fix(src, tmp_path / "fixed.usda", PROFILE)
    assert validate(tmp_path / "fixed.usda")["issues"] == []
    assert src.read_text() == before  # the source is never touched


def test_rigid_body_gets_convex_colliders_on_every_part(tmp_path):
    summary = fix(HERE / "RB_COL_001.usda", tmp_path / "f.usda", PROFILE)
    stage = Usd.Stage.Open(str(tmp_path / "f.usda"))
    for path in ("/Asset/Body/Visual", "/Prototypes/bolt/Geom"):
        prim = stage.GetPrimAtPath(path)
        assert prim.HasAPI(UsdPhysics.CollisionAPI)
        approx = UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get()
        assert approx == "convexDecomposition"
    assert summary["colliders"] == {"sources": 2, "drawn": 2, "unreachable": 0}


def test_mass_is_density_times_volume(tmp_path):
    summary = fix(HERE / "RB_007.usda", tmp_path / "f.usda", PROFILE)
    stage = Usd.Stage.Open(str(tmp_path / "f.usda"))
    mass = UsdPhysics.MassAPI(stage.GetPrimAtPath("/Asset/Body")).GetMassAttr().Get()
    assert mass == pytest.approx(BOX_KG + BOLT_KG, rel=1e-4)
    assert summary["mass"]["by_material_kg"] == {
        "steel": pytest.approx(BOX_KG, abs=0.01),
        "zinc": pytest.approx(BOLT_KG, abs=0.01),
    }


def test_labels_come_from_the_name_map(tmp_path):
    summary = fix(HERE / "SL_001.usda", tmp_path / "f.usda", PROFILE)
    stage = Usd.Stage.Open(str(tmp_path / "f.usda"), Usd.Stage.LoadAll)
    bolt_geom = stage.GetPrimAtPath("/Asset/Body/Bolt_1/Geom")
    assert bolt_geom.IsInstanceProxy()
    assert label_of(bolt_geom) == ["bolt"]
    assert label_of(stage.GetPrimAtPath("/Asset/Body/Visual")) == ["box"]
    # the bolt label sits on the instance prim, not inside the prototype
    assert stage.GetPrimAtPath("/Asset/Body/Bolt_1").HasAPI(UsdSemantics.LabelsAPI, "class")
    assert summary["labels"] == {"prims": 2, "by_label": {"bolt": 1, "box": 1}, "conflicts": 0}


def test_physics_materials_override_render_bindings(tmp_path):
    fix(HERE / "good.usda", tmp_path / "f.usda", PROFILE)
    stage = Usd.Stage.Open(str(tmp_path / "f.usda"))
    visual = stage.GetPrimAtPath("/Asset/Body/Visual")
    assert has_physics_material(visual)
    physics, _ = UsdShade.MaterialBindingAPI(visual).ComputeBoundMaterial(PHYSICS_PURPOSE)
    assert physics.GetPath() == "/Asset/PhysicsMaterials/steel"
    assert UsdPhysics.MaterialAPI(physics.GetPrim()).GetDensityAttr().Get() == 7850
    render, _ = UsdShade.MaterialBindingAPI(visual).ComputeBoundMaterial()
    assert render.GetPath() == "/Asset/Looks/Steel"


def test_good_fixture_keeps_passing_and_keeps_its_data(tmp_path):
    summary = fix(HERE / "good.usda", tmp_path / "f.usda", PROFILE)
    assert validate(tmp_path / "f.usda")["issues"] == []
    assert summary["colliders"]["sources"] == 0
    assert summary["labels"]["prims"] == 0
    assert summary["mass"]["set_on_bodies"] == {}  # the body already has 2 kg


def test_fallback_material_uses_display_color(tmp_path):
    src = tmp_path / "src.usda"
    shutil.copy(HERE / "FT_MAT_001.usda", src)
    stage = Usd.Stage.Open(str(src))
    UsdGeom.Gprim(stage.GetPrimAtPath("/Asset/Body/Visual")).CreateDisplayColorAttr(
        [Gf.Vec3f(1.0, 0.5, 0.0)]
    )
    stage.Save()
    assert fix(src, tmp_path / "f.usda", PROFILE)["render_materials_bound"] == 1
    fixed = Usd.Stage.Open(str(tmp_path / "f.usda"))
    material, _ = UsdShade.MaterialBindingAPI(
        fixed.GetPrimAtPath("/Asset/Body/Visual")
    ).ComputeBoundMaterial()
    assert material.GetPath() == "/Asset/Looks/FT_Color_FF8000"


def _no_physics_asset(path):
    stage = Usd.Stage.CreateNew(str(path))
    build_good(stage)
    stage.ClearMetadata(UsdPhysics.Tokens.kilogramsPerUnit)
    body = stage.GetPrimAtPath("/Asset/Body")
    body.RemoveAPI(UsdPhysics.RigidBodyAPI)
    body.RemoveAPI(UsdPhysics.MassAPI)
    body.RemoveProperty("physics:mass")
    stage.GetPrimAtPath("/Asset/Body/Visual").RemoveAPI(UsdPhysics.CollisionAPI)
    stage.Save()
    return path


def test_static_profile_gives_triangle_mesh_colliders_and_no_body(tmp_path):
    src = _no_physics_asset(tmp_path / "src.usda")
    assert [r["id"] for r in validate(src)["rules"] if r["status"] == "fail"] == ["RB.COL.001"]
    summary = fix(src, tmp_path / "f.usda", PROFILE)
    stage = Usd.Stage.Open(str(tmp_path / "f.usda"))
    geom = stage.GetPrimAtPath("/Prototypes/bolt/Geom")
    assert UsdPhysics.MeshCollisionAPI(geom).GetApproximationAttr().Get() == "none"
    assert not Context(stage).rigid_bodies
    assert summary["kilograms_per_unit_set"] is True
    assert validate(tmp_path / "f.usda")["issues"] == []


def test_dynamic_profile_adds_a_body_with_mass(tmp_path):
    src = _no_physics_asset(tmp_path / "src.usda")
    summary = fix(src, tmp_path / "f.usda", replace(PROFILE, body=DYNAMIC))
    stage = Usd.Stage.Open(str(tmp_path / "f.usda"))
    root = stage.GetPrimAtPath("/Asset")
    assert root.HasAPI(UsdPhysics.RigidBodyAPI)
    assert UsdPhysics.MassAPI(root).GetMassAttr().Get() == pytest.approx(BOX_KG + BOLT_KG, 1e-4)
    visual = stage.GetPrimAtPath("/Asset/Body/Visual")
    assert UsdPhysics.MeshCollisionAPI(visual).GetApproximationAttr().Get() == (
        "convexDecomposition"
    )
    assert summary["rigid_body_added"] == "/Asset"
    assert validate(tmp_path / "f.usda")["issues"] == []


def test_source_prim_maps_a_proxy_to_its_prototype():
    stage = Usd.Stage.Open(str(HERE / "good.usda"))
    proxy = stage.GetPrimAtPath("/Asset/Body/Bolt_1/Geom")
    src, root = source_prim(proxy)
    assert (src.GetPath(), root) == ("/Prototypes/bolt/Geom", "/Prototypes/bolt")
    visual = stage.GetPrimAtPath("/Asset/Body/Visual")
    assert source_prim(visual) == (visual, None)


def test_mesh_volume_is_signed():
    stage = Usd.Stage.CreateInMemory()
    mesh = define_box(stage, "/Box", 1.0)
    assert mesh_volume(mesh) == pytest.approx(8.0)
    attr = mesh.GetFaceVertexIndicesAttr()
    attr.Set([i for face in zip(*[iter(attr.Get())] * 4, strict=True) for i in reversed(face)])
    assert mesh_volume(mesh) == pytest.approx(-8.0)


def test_profile_errors(tmp_path):
    bad = tmp_path / "p.toml"
    bad.write_text('default_label = "x"\ndefault_material = "steel"\n')
    with pytest.raises(ValueError, match="steel"):
        load_profile(bad)
    bad.write_text(
        'body = "floating"\ndefault_label = "x"\ndefault_material = "s"\n'
        "[materials.s]\ndensity = 1\n"
    )
    with pytest.raises(ValueError, match="body"):
        load_profile(bad)
    bad.write_text('default_label = "x"\ndefault_material = "s"\n[materials.s]\ndensity = 0\n')
    with pytest.raises(ValueError, match="density"):
        load_profile(bad)


def test_fix_refuses_to_overwrite_its_source():
    with pytest.raises(ValueError, match="differ"):
        fix(HERE / "good.usda", HERE / "good.usda", PROFILE)


def test_cli_fix_prints_a_diff_and_writes_both_reports(tmp_path, capsys):
    src = tmp_path / "SL_001.usda"
    shutil.copy(HERE / "SL_001.usda", src)
    report = tmp_path / "report.json"
    assert main([str(src), "--fix", str(HERE / "profile.toml"), "--json", str(report)]) == 0
    out = capsys.readouterr().out
    assert "SL.001      fail -> pass" in out
    assert "labels: 2 prims (bolt 1, box 1)" in out
    data = json.loads(report.read_text())
    assert data["before"]["passed"] is False and data["after"]["passed"] is True
    assert data["output"].endswith("SL_001_simready.usd")


def test_material_subsets_covering_every_face_count_as_bound():
    stage = Usd.Stage.CreateInMemory()
    mesh = define_box(stage, "/Box", 1.0)
    red = UsdShade.Material.Define(stage, "/Looks/Red")
    binding = UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim())
    top = binding.CreateMaterialBindSubset("top", [0, 1, 2])
    UsdShade.MaterialBindingAPI.Apply(top.GetPrim()).Bind(red)
    found = list(RULES["FT.MAT.001"].check(Context(stage)))
    assert found == [("/Box", "3 faces not covered by a bound materialBind subset")]
    rest = binding.CreateMaterialBindSubset("rest", [3, 4, 5])
    UsdShade.MaterialBindingAPI.Apply(rest.GetPrim()).Bind(red)
    assert list(RULES["FT.MAT.001"].check(Context(stage))) == []
