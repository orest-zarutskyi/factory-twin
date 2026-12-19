"""D1: the cell scene composes, uses no absolute paths, and its zones are well formed."""

from __future__ import annotations

from pathlib import Path

import pytest
from pxr import Sdf, Usd, UsdGeom, UsdPhysics

from pipeline.simready.rules import Context
from sim.cobot_cell import cell
from sim.cobot_cell.open_cell import parse_args
from sim.cobot_cell.paths import search_paths

SCENE_FILES = sorted(cell.SCENE.parent.rglob("*.usda"))


def test_scene_files_exist():
    names = {p.relative_to(cell.SCENE.parent).as_posix() for p in SCENE_FILES}
    assert {"cell.usda", "cell/assets.usda", "cell/layout.usda", "cell/lighting.usda"} <= names


@pytest.mark.parametrize("path", SCENE_FILES, ids=lambda p: p.name)
def test_layers_parse_with_units(path: Path):
    layer = Sdf.Layer.FindOrOpen(str(path))
    assert layer is not None
    assert layer.pseudoRoot.GetInfo("upAxis") == "Z"
    assert layer.pseudoRoot.GetInfo("metersPerUnit") == 1


@pytest.fixture(scope="module")
def stage() -> Usd.Stage:
    return Usd.Stage.Open(str(cell.SCENE))


def test_sublayer_order(stage):
    root = stage.GetRootLayer()
    assert list(root.subLayerPaths) == [
        "./cell/assets.usda",
        "./cell/lighting.usda",
        "./cell/layout.usda",
    ]


def test_no_absolute_asset_paths(stage):
    """Every asset path is anchored (./) or a search path (simready/...), never absolute."""
    paths = [p for _, p in Context(stage).asset_paths]
    assert paths, "expected sublayers and references"
    for p in paths:
        assert not Path(p).is_absolute() and ":" not in p and not p.startswith("/"), p
        assert p.startswith(("./", "simready/", "converted/")), p


def test_stage_metadata(stage):
    assert UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.z
    assert UsdGeom.GetStageMetersPerUnit(stage) == 1.0
    assert UsdPhysics.GetStageKilogramsPerUnit(stage) == 1.0
    assert stage.GetDefaultPrim().GetPath() == Sdf.Path("/World")
    assert stage.GetPrimAtPath("/World/PhysicsScene").IsA(UsdPhysics.Scene)
    assert stage.GetPrimAtPath(cell.COBOT_MOUNT)


def test_zones(stage):
    zones = {z.name: z for z in cell.zones(stage)}
    assert set(zones) == {"Assembly", "Aisle", "Workstation"}
    assert zones["Workstation"].kind == "workstation"
    assert zones["Workstation"].z == pytest.approx(0.9, abs=1e-6)
    assert zones["Assembly"].z == pytest.approx(0.0, abs=1e-6)
    assert zones["Assembly"].area == pytest.approx(2.8 * 2.2, rel=1e-6)
    assert zones["Aisle"].contains(0.0, 2.5) and not zones["Aisle"].contains(0.0, 0.0)
    for name in zones:
        prim = stage.GetPrimAtPath(f"{cell.ZONES_PATH}/{name}")
        assert UsdGeom.Imageable(prim).ComputePurpose() == UsdGeom.Tokens.guide


def test_workstation_zone_on_table_top(stage):
    top = cell.world_range(stage, "/World/Layout/Workstation/Top")
    (zone,) = [z for z in cell.zones(stage) if z.name == "Workstation"]
    assert zone.z == pytest.approx(top.GetMax()[2], abs=1e-6)


def test_search_paths_parsing():
    import os

    assert search_paths(f"a{os.pathsep}{os.pathsep}b") == ["a", "b"]
    assert search_paths("") == []


def test_unresolved_reference_reported(tmp_path):
    layer = tmp_path / "s.usda"
    layer.write_text('#usda 1.0\ndef "A" (prepend references = @nope/missing.usd@) {}\n')
    assert cell.unresolved_references(Usd.Stage.Open(str(layer))) == ["nope/missing.usd"]


def test_open_cell_args():
    args = parse_args([])
    assert args.scene == cell.SCENE and args.resolver == "api" and not args.gui


USD_ROOT = Path("D:/root/library/usd")
TRANSFORMER = USD_ROOT / "simready" / "transformador_trifasico.usd"


@pytest.mark.skipif(not TRANSFORMER.is_file(), reason="needs the local SimReady transformer")
def test_transformer_resolves_and_stands_on_floor():
    cell.set_usd_core_search_path([str(USD_ROOT)])
    stage = Usd.Stage.Open(str(cell.SCENE), Usd.Stage.LoadAll)
    assert cell.unresolved_references(stage) == []
    box = cell.world_range(stage, "/World/Assets/Transformer")
    assert box.GetMin()[2] == pytest.approx(0.0, abs=1e-3)
    (assembly,) = [z for z in cell.zones(stage) if z.name == "Assembly"]
    for x, y in ((box.GetMin()[0], box.GetMin()[1]), (box.GetMax()[0], box.GetMax()[1])):
        assert assembly.contains(x, y)


def test_cobot_on_its_mount(stage):
    from sim.cobot_cell.pick_place import MOUNT

    cache = UsdGeom.XformCache()
    mount = cache.GetLocalToWorldTransform(
        stage.GetPrimAtPath(cell.COBOT_MOUNT)
    ).ExtractTranslation()
    cobot = cache.GetLocalToWorldTransform(
        stage.GetPrimAtPath("/World/Assets/Cobot")
    ).ExtractTranslation()
    assert tuple(cobot) == pytest.approx(tuple(mount))
    assert tuple(cobot) == pytest.approx(MOUNT)
    pedestal = cell.world_range(stage, "/World/Layout/CobotPedestal")
    assert pedestal.GetMax()[2] == pytest.approx(MOUNT[2], abs=1e-6)
    # The importer selects Physics = "none" (no joints or drives); the cell must pick "physx".
    # Read the authored selection: the variant set itself exists only when the asset resolves.
    spec = Sdf.Layer.FindOrOpen(str(cell.SCENE.parent / "cell" / "assets.usda")).GetPrimAtPath(
        "/World/Assets/Cobot/UR10e"
    )
    assert dict(spec.variantSelections) == {"Physics": "physx"}


def test_public_scene_uses_the_placeholder():
    public = Usd.Stage.Open(str(cell.SCENE.parent / "cell_public.usda"))
    vsets = public.GetPrimAtPath("/World/Assets/Transformer").GetVariantSets()
    assert vsets.GetVariantSelection("model") == "placeholder"
    assert cell.unresolved_references(public) == []
    box = cell.world_range(public, "/World/Assets/Transformer")
    assert box.GetMin()[2] == pytest.approx(0.0, abs=1e-6)
    assert box.GetMax()[2] == pytest.approx(1.775, abs=1e-3)  # same height as the CAD asset
    assert box.GetMax()[0] == pytest.approx(0.8226, abs=1e-3)
    gprims = [
        p for p in public.Traverse() if p.IsA(UsdGeom.Gprim) and "/Transformer/" in str(p.GetPath())
    ]
    assert gprims and all(p.HasAPI(UsdPhysics.CollisionAPI) for p in gprims)


def test_private_scene_keeps_the_cad_model():
    spec = Sdf.Layer.FindOrOpen(str(cell.SCENE.parent / "cell" / "assets.usda")).GetPrimAtPath(
        "/World/Assets/Transformer"
    )
    assert dict(spec.variantSelections) == {"model": "cad"}
