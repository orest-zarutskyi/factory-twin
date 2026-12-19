"""F1: render a synthetic bolt-defect dataset with Replicator, COCO boxes, fixed seeds.

    <ISAAC_SIM_ROOT>\\python.bat -m sim.sdg.generate --frames 200 --seed 0

Each frame: a new bolted joint (`bolted_joint.plan_joint`), plate paint, camera pose, dome and
sun light from `randomize.sample_frame(seed, i)`; then one render (Replicator `rgb` and
`bounding_box_2d_tight` annotators on one render product) and one COCO image entry. Boxes come
from the bolts' `SemanticsLabelsAPI:class` labels; tight boxes cover only the visible part.

Output: `<DATASETS_ROOT>/synthetic/bolts/<seed>-<frames>/` with `images/`, `annotations.json`
(COCO), `dataset_card.md` and `metrics.json`. Same seed and frame count, same dataset.

APIs (Isaac Sim 6.2): `omni.replicator.core` (`create.render_product`,
`AnnotatorRegistry.get_annotator("bounding_box_2d_tight", init_params={"semanticTypes": ...})`,
`orchestrator.step(rt_subframes=..., delta_time=0, pause_timeline=False)`); the stage is built
with plain `pxr`.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from collections.abc import Sequence
from pathlib import Path

from pipeline.config import get_settings
from sim.runner.kit import app_config
from sim.runner.metrics import write_metrics
from sim.sdg import coco as coco_mod
from sim.sdg.bolted_joint import CLASSES, build_distractors, build_joint, define_materials
from sim.sdg.randomize import TEXTURE_POOL, sample_frame
from sim.sdg.textures import write_textures

JOINT = "/World/Joint"
DISTRACT = "/World/Distractors"
CAMERA = "/World/Camera"
SIZE = (1024, 768)  # 4:3, like the phone photos of the real set


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--frames", type=int, default=200)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--subframes", type=int, default=4, help="RTX subframes per image")
    p.add_argument(
        "--out", help="output dir (default: <DATASETS_ROOT>/synthetic/bolts/<seed>-<frames>)"
    )
    return p.parse_args(argv)


def kelvin_to_rgb(k: float) -> tuple[float, float, float]:
    """Rough black-body colour (Tanner Helland's fit), normalised to max 1."""
    t = k / 100
    r = 255.0 if t <= 66 else 329.698727446 * (t - 60) ** -0.1332047592
    g = (
        99.4708025861 * math.log(t) - 161.1195681661
        if t <= 66
        else 288.1221695283 * (t - 60) ** -0.0755148492
    )
    b = (
        255.0
        if t >= 66
        else (0.0 if t <= 19 else 138.5177312231 * math.log(t - 10) - 305.0447927307)
    )
    rgb = [min(max(c, 0.0), 255.0) / 255 for c in (r, g, b)]
    m = max(rgb)
    return tuple(c / m for c in rgb)


def omni_pbr(stage, path: str, **inputs):
    """An OmniPBR material (the MDL shipped with Kit), textures projected in object space."""
    import omni.kit.commands
    from pxr import UsdShade

    omni.kit.commands.execute(
        "CreateMdlMaterialPrim",
        mtl_url="OmniPBR.mdl",
        mtl_name="OmniPBR",
        mtl_path=path,
        select_new_prim=False,
    )
    material = UsdShade.Material(stage.GetPrimAtPath(path))
    shader = UsdShade.Shader(stage.GetPrimAtPath(f"{path}/Shader"))
    # implicit cubes and cylinders carry no UVs, and the plate and backdrop are scaled unit
    # cubes: project the textures in world space so one tile has the same size everywhere
    set_input(shader, "project_uvw", True)
    set_input(shader, "world_or_object", True)
    set_input(shader, "texture_scale", (4.0, 4.0))
    for name, value in inputs.items():
        set_input(shader, name, value)
    return material, shader


def set_input(shader, name: str, value) -> None:
    from pxr import Gf, Sdf

    if isinstance(value, bool):
        shader.CreateInput(name, Sdf.ValueTypeNames.Bool).Set(value)
    elif isinstance(value, str):
        shader.CreateInput(name, Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(value))
    elif isinstance(value, tuple) and len(value) == 3:
        shader.CreateInput(name, Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*value))
    elif isinstance(value, tuple) and len(value) == 2:
        shader.CreateInput(name, Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(*value))
    else:
        shader.CreateInput(name, Sdf.ValueTypeNames.Float).Set(float(value))


def instance_masks(seg) -> dict[str, dict]:
    """Prim path -> COCO RLE of its instance mask, from the `instance_segmentation` annotator."""
    import numpy as np

    data = np.asarray(seg["data"])
    h, w = data.shape[:2]
    flat_all = data.reshape(h, w).ravel(order="F")
    out = {}
    for inst_id, prim_path in seg["info"]["idToLabels"].items():
        flat = (flat_all == int(inst_id)).astype(np.int8)
        if not flat.any():
            continue
        change = (np.flatnonzero(np.diff(flat)) + 1).tolist()
        out[str(prim_path)] = coco_mod.runs_to_rle(h, w, change, int(flat[0]))
    return out


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    settings = get_settings()
    out = (
        Path(args.out)
        if args.out
        else (
            settings.require("datasets_root").datasets_root
            / "synthetic"
            / "bolts"
            / f"{args.seed}-{args.frames}"
        )
    )
    (out / "images").mkdir(parents=True, exist_ok=True)
    t_start = time.perf_counter()

    from isaacsim import SimulationApp

    simulation_app = SimulationApp(app_config(settings))

    import numpy as np
    import omni.replicator.core as rep
    import omni.usd
    from PIL import Image
    from pxr import Gf, UsdGeom, UsdLux, UsdShade

    omni.usd.get_context().new_stage()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    mats = dict(define_materials(stage, "/World/Looks"))
    tex = write_textures(out / "textures", TEXTURE_POOL, args.seed)
    pbr = {
        name: omni_pbr(stage, f"/World/Looks/Pbr{name}", **inputs)
        for name, inputs in {
            "Paint": {"metallic_constant": 0.0},
            "Rust": {"metallic_constant": 0.0, "reflection_roughness_constant": 0.9},
            "Zinc": {
                "diffuse_color_constant": (0.72, 0.73, 0.75),
                "metallic_constant": 1.0,
                "reflection_roughness_constant": 0.3,
            },
            "Steel": {
                "diffuse_color_constant": (0.55, 0.56, 0.58),
                "metallic_constant": 0.85,
                "reflection_roughness_constant": 0.45,
            },
        }.items()
    }
    mats.update({k: m for k, (m, _) in pbr.items()})
    paint, rust = pbr["Paint"][1], pbr["Rust"][1]

    # backdrop: the steel member the plate is bolted to, larger than any view
    back = UsdGeom.Cube.Define(stage, "/World/Backdrop")
    back.CreateSizeAttr(1.0)
    back.AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.012 - 0.01))
    back.AddScaleOp().Set(Gf.Vec3f(4.0, 4.0, 0.02))
    back_binding = UsdShade.MaterialBindingAPI.Apply(back.GetPrim())

    dome = UsdLux.DomeLight.Define(stage, "/World/Dome")
    sun = UsdLux.DistantLight.Define(stage, "/World/Sun")
    sun.CreateAngleAttr(0.53)
    sun_rot = sun.AddRotateXYZOp()
    cam = UsdGeom.Camera.Define(stage, CAMERA)
    cam.CreateFocalLengthAttr(26.0)  # ~ phone main camera, 35 mm-equivalent
    cam.CreateHorizontalApertureAttr(36.0)
    cam.CreateVerticalApertureAttr(27.0)
    cam.CreateClippingRangeAttr((0.01, 100.0))
    cam_op = cam.AddTransformOp()

    rp = rep.create.render_product(CAMERA, SIZE)
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    boxes = rep.AnnotatorRegistry.get_annotator(
        "bounding_box_2d_tight", init_params={"semanticTypes": ["class"]}
    )
    instances = rep.AnnotatorRegistry.get_annotator(
        "instance_segmentation", init_params={"semanticTypes": ["class"]}
    )
    rgb.attach(rp)
    boxes.attach(rp)
    instances.attach(rp)

    doc = coco_mod.Coco(
        info={
            "description": "factory-twin F1 synthetic bolt defects (Isaac Sim 6.2 Replicator)",
            "version": "0.1",
            "seed": args.seed,
            "frames": args.frames,
        }
    )
    render_s = []
    planned = {c: 0 for c in CLASSES}
    for i in range(args.frames):
        f = sample_frame(args.seed, i)
        if stage.GetPrimAtPath(JOINT):
            stage.RemovePrim(JOINT)
        build_joint(stage, JOINT, f.bolts, mats)
        if stage.GetPrimAtPath(DISTRACT):
            stage.RemovePrim(DISTRACT)
        build_distractors(stage, DISTRACT, f.distractors, mats)
        back_binding.Bind(mats[f.backdrop])
        set_input(rust, "diffuse_texture", str(tex["rust"][f.rust_texture]))
        set_input(paint, "diffuse_texture", str(tex["paint"][f.paint_texture]))
        set_input(paint, "reflection_roughness_constant", f.paint_roughness)
        for b in f.bolts:
            planned[b.state] += 1
        set_input(paint, "diffuse_tint", f.paint)
        color = Gf.Vec3f(*kelvin_to_rgb(f.color_temperature_k))
        dome.CreateIntensityAttr(f.dome_intensity)
        dome.CreateColorAttr(color)
        sun.CreateIntensityAttr(f.sun_intensity)
        sun.CreateColorAttr(color)
        # a distant light shines along its -Z; tilt it down from the zenith, then turn it
        sun_rot.Set(Gf.Vec3f(90 - f.sun_elevation_deg, 0, f.sun_azimuth_deg))
        view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*f.eye), Gf.Vec3d(*f.target), Gf.Vec3d(0, 0, 1))
        roll = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), f.roll_deg))
        cam_op.Set((view * roll).GetInverse())

        t0 = time.perf_counter()
        rep.orchestrator.step(rt_subframes=args.subframes, delta_time=0.0, pause_timeline=False)
        image = np.asarray(rgb.get_data())[:, :, :3]
        bb = boxes.get_data()
        seg = instances.get_data()
        render_s.append(time.perf_counter() - t0)

        name = f"{i:05d}.png"
        Image.fromarray(image).save(out / "images" / name, compress_level=1)
        image_id = doc.add_image(f"images/{name}", SIZE[0], SIZE[1], seed=f.seed)
        id_to_labels = bb["info"]["idToLabels"]
        masks = instance_masks(seg)
        for row, prim_path in zip(bb["data"], bb["info"]["primPaths"], strict=True):
            label = id_to_labels.get(str(row["semanticId"]), {}).get("class", "")
            rle = masks.get(prim_path)
            occ = float(row["occlusionRatio"]) if "occlusionRatio" in row.dtype.names else None
            doc.add_box(
                image_id,
                label,
                float(row["x_min"]),
                float(row["y_min"]),
                float(row["x_max"]) + 1,
                float(row["y_max"]) + 1,
                occlusion=None if occ is None else round(occ, 3),
                **({"segmentation": rle, "mask_area": coco_mod.rle_area(rle)} if rle else {}),
            )
    doc.write(out / "annotations.json")
    st = coco_mod.stats(doc.to_dict())
    warm = render_s[3:] or render_s
    metrics = {
        "frames": args.frames,
        "seed": args.seed,
        "resolution": list(SIZE),
        "rt_subframes": args.subframes,
        "bolts_planned": planned,
        "dataset": st,
        "skipped_boxes": doc.skipped,
        "seconds_per_frame": {
            "median": round(sorted(warm)[len(warm) // 2], 3),
            "max": round(max(warm), 3),
        },
        "total_s": round(time.perf_counter() - t_start, 1),
    }
    write_metrics(out, metrics)
    (out / "dataset_card.md").write_text(coco_mod.dataset_card(metrics), encoding="utf-8")
    print(
        f"[sdg] {st['images']} images, {st['boxes']} boxes {st['per_class']} -> {out}", flush=True
    )
    print(json.dumps(metrics["seconds_per_frame"]), flush=True)
    rgb.detach()
    boxes.detach()
    simulation_app.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
