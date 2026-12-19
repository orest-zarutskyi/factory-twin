"""Render and assemble the v0.1 video (R0.1), with the placeholder or the original transformer.

    <ISAAC_SIM_ROOT>\\python.bat -m sim.release.make_video              # placeholder, publishable
    <ISAAC_SIM_ROOT>\\python.bat -m sim.release.make_video --model cad  # GrabCAD model

`--model cad` renders the original GrabCAD transformer. Publish that version only after the
author's written permission is recorded in docs/DATA_SOURCES.md; until then it is for local
review. Nothing is uploaded by this script.

Steps, all in one Isaac Sim process:
1. camera coverage of the chosen scene (E1 code) -> heatmaps for the coverage card;
2. orbit of the cell, robot at home (one 1920x1080 render product);
3. the D2 pick-and-place with velocity feed-forward, recorded at once from a hero camera, a
   side camera and the four coverage cameras (tiled 2 x 2); tracking error is measured on the
   way and goes into a caption;
4. cards and caption overlays (Pillow), clips and the final MP4 (ffmpeg).

Output: `<MEDIA_ROOT>/release/v0.1/<model>/<timestamp>/factory_twin_v0.1_<model>.mp4` plus the
frames, cards and `metrics.json`. `--keep-frames` keeps the PNG sequences.

APIs (Isaac Sim 6.2): `omni.replicator.core` (`create.render_product`, `AnnotatorRegistry`,
`orchestrator.step(delta_time=0, pause_timeline=False)`),
`isaacsim.core.experimental.prims.Articulation`,
`isaacsim.core.simulation_manager.SimulationManager`.
"""

from __future__ import annotations

import argparse
import math
import shutil
import subprocess
import sys
import time
from collections.abc import Sequence
from datetime import datetime
from pathlib import Path

from pipeline.config import get_settings
from sim.release import video
from sim.runner.kit import app_config
from sim.runner.metrics import write_metrics

COBOT = "/World/Assets/Cobot/UR10e"
CAMERAS = "/World/VideoCameras"
GRID_SET = "proposed_4"


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--model", choices=sorted(video.SCENES), default="placeholder")
    p.add_argument("--speed", type=float, default=0.7, help="trajectory speed, fraction of limits")
    p.add_argument("--subframes", type=int, default=2, help="RTX subframes per captured frame")
    p.add_argument("--keep-frames", action="store_true")
    p.add_argument("--out", help="output dir (default: <MEDIA_ROOT>/release/v0.1/<model>/<ts>)")
    return p.parse_args(argv)


def look_at(eye, target):
    from pxr import Gf

    return (
        Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse()
    )


def define_camera(stage, name: str, eye, target, hfov_deg: float = 60.0):
    from pxr import UsdGeom

    cam = UsdGeom.Camera.Define(stage, f"{CAMERAS}/{name}")
    aperture = 36.0
    cam.CreateHorizontalApertureAttr(aperture)
    cam.CreateVerticalApertureAttr(aperture * 9 / 16)
    cam.CreateFocalLengthAttr(aperture / 2 / math.tan(math.radians(hfov_deg) / 2))
    cam.CreateClippingRangeAttr((0.05, 100.0))
    op = cam.AddTransformOp()
    op.Set(look_at(eye, target))
    return cam, op


class Recorder:
    """Render products + rgb annotators; `capture()` renders once and saves one PNG per output."""

    def __init__(self, outputs: dict[str, tuple[str, tuple[int, int]]], root: Path, subframes: int):
        import omni.replicator.core as rep

        self.rep, self.root, self.subframes = rep, root, subframes
        self.items = {}
        for name, (camera, size) in outputs.items():
            rp = rep.create.render_product(camera, size, name=f"video_{name}")
            ann = rep.AnnotatorRegistry.get_annotator("rgb")
            ann.attach(rp)
            (root / name).mkdir(parents=True, exist_ok=True)
            self.items[name] = (rp, ann)
        self.count = 0

    def frames(self) -> dict[str, object]:
        import numpy as np

        self.rep.orchestrator.step(
            rt_subframes=self.subframes, delta_time=0.0, pause_timeline=False
        )
        return {n: np.asarray(ann.get_data())[:, :, :3] for n, (_, ann) in self.items.items()}

    def warm_up(self, n: int = 8) -> None:
        for _ in range(n):
            self.frames()

    def close(self) -> None:
        for rp, ann in self.items.values():
            ann.detach()
            rp.destroy()


def save(img, path: Path) -> None:
    from PIL import Image

    Image.fromarray(img).save(path, compress_level=1)


def tile(images: Sequence) -> object:
    import numpy as np

    top = np.concatenate(images[:2], axis=1)
    bottom = np.concatenate(images[2:4], axis=1)
    return np.concatenate([top, bottom], axis=0)


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    settings = get_settings().require("usd_root", "media_root")
    out = (
        Path(args.out)
        if args.out
        else (
            settings.media_root
            / "release"
            / "v0.1"
            / args.model
            / datetime.now().strftime("%Y%m%d-%H%M%S")
        )
    )
    frames_root = out / "frames"
    out.mkdir(parents=True, exist_ok=True)
    ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        raise SystemExit("ffmpeg not found on PATH")
    scene = video.SCENES[args.model]
    t_start = time.perf_counter()

    from isaacsim import SimulationApp

    simulation_app = SimulationApp(app_config(settings))

    import numpy as np
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.simulation_manager import SimulationManager

    from sim.camera_coverage import run_coverage
    from sim.camera_coverage.coverage import load_config
    from sim.cobot_cell import pick_place
    from sim.cobot_cell.kinematics import Chain
    from sim.cobot_cell.trajectory import tracking_stats
    from sim.release import cards

    # 1. coverage: opens the scene, starts physics, puts the cobot at home, writes heatmaps
    cov_args = run_coverage.parse_args(["--scene", str(scene)])
    coverage = run_coverage.run(simulation_app, settings, cov_args, out / "coverage")
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    model_sel = (
        stage.GetPrimAtPath("/World/Assets/Transformer")
        .GetVariantSets()
        .GetVariantSelection("model")
    )
    if model_sel != ("placeholder" if args.model == "placeholder" else "cad"):
        raise RuntimeError(f"scene {scene} selects transformer model {model_sel!r}")

    # trajectory
    urdf = settings.usd_root / "converted" / "ur10e" / "ur10e.urdf"
    chain = Chain.from_urdf(
        urdf.read_text(encoding="utf-8"), pick_place.BASE_LINK, pick_place.TIP_LINK
    )
    traj = pick_place.plan(chain, args.speed)
    names = [j.name for j in chain.actuated]
    robot = Articulation(COBOT)
    order = [robot.dof_names.index(n) for n in names]

    def to_dofs(values) -> np.ndarray:
        q = np.zeros((1, len(robot.dof_names)), dtype=np.float32)
        for k, idx in enumerate(order):
            q[0, idx] = values[k]
        return q

    def hold_start() -> None:
        start = to_dofs(traj.start)
        robot.set_dof_positions(start)
        robot.set_dof_velocities(np.zeros_like(start))
        robot.set_dof_position_targets(start)
        robot.set_dof_velocity_targets(np.zeros_like(start))
        SimulationManager.step(steps=60)

    timings = {}
    # 2. orbit
    t0 = time.perf_counter()
    hold_start()
    orbit_s = next(
        s.seconds for s in video.shot_list(args.model, traj.duration, None) if s.name == "orbit"
    )
    _, orbit_op = define_camera(
        stage, "Orbit", video.orbit_eye(0, orbit_s), video.ORBIT_CENTER, 55.0
    )
    rec = Recorder({"orbit": (f"{CAMERAS}/Orbit", video.SIZE)}, frames_root, args.subframes)
    n_orbit = round(orbit_s * video.FPS)
    for i in range(n_orbit):
        orbit_op.Set(look_at(video.orbit_eye(i / video.FPS, orbit_s), video.ORBIT_CENTER))
        if i == 0:
            rec.warm_up()
        save(rec.frames()["orbit"], frames_root / "orbit" / f"{i:05d}.png")
    rec.close()
    timings["orbit_s"] = round(time.perf_counter() - t0, 1)

    # 3. pick-and-place from six cameras at once
    t0 = time.perf_counter()
    define_camera(stage, "Hero", *video.HERO_VIEW, 55.0)
    define_camera(stage, "Side", *video.SIDE_VIEW, 55.0)
    config = load_config(cov_args.config)
    grid_cams = config.camera_set(GRID_SET).cameras
    for c in grid_cams:
        define_camera(stage, c.name, c.position, c.target, c.hfov_deg)
    half = (video.SIZE[0] // 2, video.SIZE[1] // 2)
    outputs = {"hero": (f"{CAMERAS}/Hero", video.SIZE), "side": (f"{CAMERAS}/Side", video.SIZE)}
    outputs |= {c.name: (f"{CAMERAS}/{c.name}", half) for c in grid_cams}
    rec = Recorder(outputs, frames_root, args.subframes)
    (frames_root / "cameras").mkdir(parents=True, exist_ok=True)
    hold_start()
    rec.warm_up()
    dt = 1 / 120
    every = round(1 / (video.FPS * dt))
    steps = math.ceil(traj.duration / dt)
    commanded, measured, frame = [], [], 0
    for i in range(steps + 1):
        q_cmd, qd_cmd = traj.sample(i * dt)
        robot.set_dof_position_targets(to_dofs(q_cmd))
        robot.set_dof_velocity_targets(to_dofs(qd_cmd))
        SimulationManager.step(steps=1)
        q = robot.get_dof_positions().numpy()[0]
        commanded.append(q_cmd)
        measured.append([float(q[idx]) for idx in order])
        if i % every == 0:
            imgs = rec.frames()
            save(imgs["hero"], frames_root / "hero" / f"{frame:05d}.png")
            save(imgs["side"], frames_root / "side" / f"{frame:05d}.png")
            save(
                tile([imgs[c.name] for c in grid_cams]),
                frames_root / "cameras" / f"{frame:05d}.png",
            )
            frame += 1
    rec.close()
    timings["pick_place_s"] = round(time.perf_counter() - t0, 1)
    stats = tracking_stats(names, commanded, measured)
    rms = max(s["rms_deg"] for s in stats.values())
    simulation_app.update()

    # 4. cards, clips, final video
    t0 = time.perf_counter()
    shots = video.shot_list(args.model, frame / video.FPS, rms)
    cards_dir, clips_dir = out / "cards", out / "clips"
    cards_dir.mkdir(exist_ok=True)
    clips_dir.mkdir(exist_ok=True)
    stills = {
        "title": cards.title_card(cards_dir / "title.png", args.model),
        "coverage": cards.coverage_card(
            cards_dir / "coverage.png", coverage["sets"], coverage["min_px_per_m"]
        ),
        "runner": cards.runner_card(cards_dir / "runner.png", video.RUNNER_LINES),
        "end": cards.end_card(cards_dir / "end.png", video.credits(args.model)),
    }
    clips = []
    for k, shot in enumerate(shots):
        overlay = (
            cards.caption_overlay(cards_dir / f"caption_{shot.name}.png", shot.caption)
            if shot.caption
            else None
        )
        src = stills[shot.name] if shot.kind == "card" else frames_root / shot.name
        clip = clips_dir / f"{k:02d}_{shot.name}.mp4"
        subprocess.run(video.clip_command(ffmpeg, shot, src, overlay, clip), check=True)
        clips.append(clip)
    list_file = clips_dir / "concat.txt"
    list_file.write_text(video.concat_list(clips), encoding="utf-8")
    mp4 = out / f"factory_twin_v0.1_{args.model}.mp4"
    subprocess.run(video.concat_command(ffmpeg, list_file, mp4), check=True)
    timings["assemble_s"] = round(time.perf_counter() - t0, 1)
    if not args.keep_frames:
        shutil.rmtree(frames_root)

    metrics = {
        "model": args.model,
        "scene": str(scene),
        "video": str(mp4),
        "seconds": round(video.total_seconds(shots), 2),
        "shots": [
            {"name": s.name, "seconds": round(s.seconds, 2), "caption": s.caption} for s in shots
        ],
        "tracking_worst_rms_deg": round(rms, 4),
        "coverage": {n: s["zones"] for n, s in coverage["sets"].items()},
        "timings": timings | {"total_s": round(time.perf_counter() - t_start, 1)},
    }
    write_metrics(out, metrics)
    print(f"[make_video] {args.model}: {metrics['seconds']} s -> {mp4}", flush=True)
    simulation_app.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
