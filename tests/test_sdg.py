"""F1: procedural bolted joint, seeded randomization, COCO builder (pure parts)."""

from __future__ import annotations

import json
import math

import pytest
from pxr import Usd, UsdGeom, UsdSemantics

from sim.sdg import bolted_joint as bj
from sim.sdg import coco
from sim.sdg.generate import kelvin_to_rgb, parse_args
from sim.sdg.randomize import sample_frame


def test_plan_is_deterministic_and_centred():
    a, b = bj.plan_joint(7, 2, 3), bj.plan_joint(7, 2, 3)
    assert a == b and a != bj.plan_joint(8, 2, 3)
    assert sum(s.x for s in a) == pytest.approx(0.0) and sum(s.y for s in a) == pytest.approx(0.0)
    assert all(s.state in bj.CLASSES for s in a)
    assert all((s.lift_m > 0) == (s.state == "loosened") for s in a)


def test_class_mix_follows_the_weights():
    specs = [s for seed in range(400) for s in bj.plan_joint(seed, 2, 3)]
    counts = bj.class_counts(specs)
    for c, w in bj.DEFAULT_WEIGHTS.items():
        assert counts[c] / len(specs) == pytest.approx(w, abs=0.03)


def test_hex_prism_is_closed():
    pts, counts, idx = bj.hex_prism(0.03, 0.016)
    assert len(pts) == 12 and counts == [6, 6] + [4] * 6 and len(idx) == sum(counts)
    across = min(math.hypot(x, y) for x, y, _ in pts) * 2  # flats are not at the vertices
    assert across == pytest.approx(0.03 / math.sqrt(3) * 2)
    edges = {}
    start = 0
    for n in counts:
        face = idx[start : start + n]
        for k in range(n):
            e = tuple(sorted((face[k], face[(k + 1) % n])))
            edges[e] = edges.get(e, 0) + 1
        start += n
    assert set(edges.values()) == {2}  # every edge shared by two faces: watertight


def test_joint_usd_labels_every_bolt(tmp_path):
    path = bj.write_joint(tmp_path / "j.usda", seed=7)
    stage = Usd.Stage.Open(str(path))
    specs = bj.plan_joint(7)
    for s in specs:
        prim = stage.GetPrimAtPath(f"/Joint/Geom/Bolt_{s.index}")
        labels = UsdSemantics.LabelsAPI(prim, "class").GetLabelsAttr().Get()
        assert list(labels) == [s.state]
        kids = {c.GetName() for c in prim.GetChildren()}
        assert kids == (
            {"Hole"}
            if s.state == "missing"
            else {"Washer", "Nut", "Shank"} | ({"Stain"} if s.state == "corroded" else set())
        )
    plate = stage.GetPrimAtPath("/Joint/Geom/Plate")
    assert not UsdSemantics.LabelsAPI(plate, "class").GetLabelsAttr()  # plate: no class box
    assert UsdGeom.GetStageUpAxis(stage) == "Z" and UsdGeom.GetStageMetersPerUnit(stage) == 1.0


def test_loosened_nut_is_lifted(tmp_path):
    stage = Usd.Stage.CreateInMemory()
    mats = bj.define_materials(stage)
    spec = bj.BoltSpec(0, 0.0, 0.0, "loosened", lift_m=0.008)
    bj.build_joint(stage, "/J", [spec], mats)
    nut = UsdGeom.Xformable(stage.GetPrimAtPath("/J/Bolt_0/Nut"))
    z = nut.ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()[2]
    assert z == pytest.approx(0.008 + bj.WASHER_T)


def test_frames_are_seeded():
    assert sample_frame(0, 5) == sample_frame(0, 5)
    assert sample_frame(0, 5) != sample_frame(0, 6) != sample_frame(1, 5)
    for i in range(50):
        f = sample_frame(3, i)
        d = math.dist(f.eye, f.target)
        assert 0.25 <= d <= 0.8 + 1e-3
        elev = math.degrees(math.asin((f.eye[2] - f.target[2]) / d))
        assert 35 - 0.1 <= elev <= 90
        assert len(f.bolts) == f.rows * f.cols


def test_coco_builder_and_stats(tmp_path):
    doc = coco.Coco(info={"seed": 0})
    a = doc.add_image("images/00000.png", 100, 80)
    b = doc.add_image("images/00001.png", 100, 80)
    assert doc.add_box(a, "fixed", 10, 10, 30, 40)
    assert doc.add_box(a, "missing", 50, 50, 60, 60)
    assert not doc.add_box(b, "plate", 0, 0, 50, 50)
    assert not doc.add_box(b, "loosened", 0, 0, 2, 50)
    assert doc.skipped == {"unknown_class": 1, "too_small": 1}
    d = json.loads(doc.write(tmp_path / "a.json").read_text(encoding="utf-8"))
    assert (
        d["annotations"][0]["bbox"] == [10, 10, 20, 30] and d["annotations"][0]["category_id"] == 1
    )
    assert [c["name"] for c in d["categories"]] == list(bj.CLASSES)
    st = coco.stats(d)
    assert st["per_class"] == {"fixed": 1, "loosened": 0, "missing": 1, "corroded": 0}
    assert st["boxes_per_image"] == {"min": 0, "max": 2}
    card = coco.dataset_card(
        {
            "frames": 2,
            "seed": 0,
            "resolution": [100, 80],
            "rt_subframes": 4,
            "seconds_per_frame": {"median": 0.07},
            "dataset": st,
        }
    )
    assert "--frames 2 --seed 0" in card and "| missing | 1 | 1 |" in card


def test_colour_temperature_and_args():
    warm, cold = kelvin_to_rgb(3000), kelvin_to_rgb(6500)
    assert max(warm) == pytest.approx(1.0) and warm[0] > warm[2]
    assert cold[2] / cold[0] > warm[2] / warm[0]
    a = parse_args([])
    assert a.frames == 200 and a.seed == 0


def test_rle_matches_the_reference_and_counts_area():
    mask = [
        [0, 1, 1, 0],
        [0, 1, 0, 0],
        [1, 1, 0, 1],
    ]
    rle = coco.mask_to_rle(mask)
    # column-major: col0 = 0,0,1  col1 = 1,1,1  col2 = 1,0,0  col3 = 0,0,1
    assert rle == {"size": [3, 4], "counts": [2, 5, 4, 1]}
    assert coco.rle_area(rle) == sum(map(sum, mask))
    starts_on = coco.mask_to_rle([[1, 0], [1, 0]])
    assert starts_on["counts"][0] == 0 and coco.rle_area(starts_on) == 2


def test_distractors_are_seeded_unlabelled_parts(tmp_path):
    from sim.sdg.randomize import BACKDROPS, TEXTURE_POOL

    frames = [sample_frame(0, i) for i in range(60)]
    kinds = {d.kind for f in frames for d in f.distractors}
    assert kinds == set(bj.DISTRACTORS)
    assert all(0 <= len(f.distractors) <= 4 for f in frames)
    assert all(0 <= f.rust_texture < TEXTURE_POOL and f.backdrop in BACKDROPS for f in frames)
    stage = Usd.Stage.CreateInMemory()
    mats = bj.define_materials(stage)
    paths = bj.build_distractors(stage, "/D", frames[0].distractors or frames[1].distractors, mats)
    for p in paths:
        prim = stage.GetPrimAtPath(p)
        assert not UsdSemantics.LabelsAPI(prim, "class").GetLabelsAttr()
        assert list(UsdSemantics.LabelsAPI(prim, "part").GetLabelsAttr().Get()) == ["distractor"]


def test_procedural_textures_are_seeded():
    np = pytest.importorskip("numpy")
    pytest.importorskip("PIL")
    from sim.sdg import textures

    a, b = textures.rust_texture(64, 3), textures.rust_texture(64, 3)
    assert a.shape == (64, 64, 3) and np.array_equal(a, b)
    wear = textures.paint_wear_texture(64, 5, wear=0.05)
    assert 0.02 < (wear[..., 0] < 150).mean() < 0.09
