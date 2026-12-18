"""Play the D2 pick-and-place trajectory on the UR10e in the cell and measure joint tracking.

    <ISAAC_SIM_ROOT>\\python.bat -m sim.cobot_cell.cobot_trajectory [--speed 0.7] [--clip]

The trajectory (`pick_place.plan`) is a list of joint-space quintic segments. Every physics step
the script sets the joint position targets (mode `position`), or position and velocity targets
(mode `feedforward`: the drive's damping term then pushes along the commanded velocity instead of
braking against it), steps PhysX and reads the joint positions back. It also compares the pose of
`wrist_3_link` from PhysX with forward kinematics computed from the URDF: the imported USD must
move like the URDF says.

Writes `metrics.json` (per-joint RMS / max error per mode, FK check, step times) and with
`--clip` a 30 fps MP4 of the first mode from a fixed camera (local only: the transformer may not
be shown publicly yet, see docs/DATA_SOURCES.md).

APIs (Isaac Sim 6.2): `isaacsim.core.experimental.prims.Articulation` (`dof_names`,
`set_dof_positions`, `set_dof_position_targets`, `set_dof_velocity_targets`, `get_dof_positions`),
`isaacsim.core.experimental.prims.RigidPrim.get_world_poses`,
`isaacsim.core.simulation_manager.SimulationManager` (`setup_simulation`, `initialize_physics`,
`step`), `omni.replicator.core` render product + `rgb` annotator for the clip.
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
from sim.cobot_cell.paths import SCENE, search_paths
from sim.runner.kit import app_config
from sim.runner.metrics import resolve_out_dir, summarize_ms, write_metrics

RUN_NAME = "cobot_trajectory"
COBOT = "/World/Assets/Cobot/UR10e"
CAMERA = "/World/ClipCamera"
CLIP_EYE = (3.1, -3.7, 2.6)
CLIP_TARGET = (0.4, -0.9, 1.15)
CLIP_SIZE = (1280, 720)
MODES = ("position", "feedforward")


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--scene", type=Path, default=SCENE)
    p.add_argument("--urdf", type=Path, help="default: USD_ROOT/converted/ur10e/ur10e.urdf")
    p.add_argument("--speed", type=float, default=0.7, help="fraction of the joint limits")
    p.add_argument("--dt", type=float, default=1 / 120)
    p.add_argument("--settle-s", type=float, default=0.5)
    p.add_argument("--modes", nargs="+", choices=MODES, default=list(MODES))
    p.add_argument("--clip", action="store_true", help="record an MP4 of the first mode")
    p.add_argument("--fps", type=int, default=30)
    p.add_argument("--keep-frames", action="store_true")
    p.add_argument("--out", help="output dir (default: <MEDIA_ROOT>/runs/cobot_trajectory/<ts>)")
    return p.parse_args(argv)


def position_error(a: Sequence[float], b: Sequence[float]) -> float:
    return math.dist(a, b)


def run(simulation_app, settings, args: argparse.Namespace, out_dir: Path) -> dict[str, object]:
    """Everything after SimulationApp started; also called by the J1 runner."""
    urdf = args.urdf or settings.usd_root / "converted" / "ur10e" / "ur10e.urdf"

    from sim.cobot_cell import pick_place
    from sim.cobot_cell.kinematics import Chain
    from sim.cobot_cell.trajectory import tracking_stats

    urdf_text = urdf.read_text(encoding="utf-8")
    chain = Chain.from_urdf(urdf_text, pick_place.BASE_LINK, pick_place.TIP_LINK)
    wrist = Chain.from_urdf(urdf_text, pick_place.BASE_LINK, "wrist_3_link")
    traj = pick_place.plan(chain, args.speed)
    names = [j.name for j in chain.actuated]

    import numpy as np
    from isaacsim.core.experimental.prims import Articulation, RigidPrim
    from isaacsim.core.simulation_manager import SimulationManager
    from pxr import Gf, UsdGeom

    from sim.runner.kit_stage import open_scene

    stage, open_s = open_scene(simulation_app, args.scene, search_paths(settings.ar_search_path))
    if not stage.GetPrimAtPath(COBOT):
        raise RuntimeError(f"{COBOT} missing in {args.scene}")

    SimulationManager.setup_simulation(dt=args.dt)
    SimulationManager.initialize_physics()
    robot = Articulation(COBOT)
    order = [robot.dof_names.index(n) for n in names]  # trajectory joint -> articulation DOF
    wrist_link = RigidPrim(next(p for p in robot.link_paths[0] if p.endswith("/wrist_3_link")))

    def to_dofs(values: Sequence[float]) -> np.ndarray:
        out = np.zeros((1, len(robot.dof_names)), dtype=np.float32)
        for k, idx in enumerate(order):
            out[0, idx] = values[k]
        return out

    def from_dofs(arr) -> list[float]:
        a = arr.numpy()[0]
        return [float(a[idx]) for idx in order]

    clip = None
    if args.clip:
        import omni.replicator.core as rep

        cam = UsdGeom.Camera.Define(stage, CAMERA)
        cam.CreateFocalLengthAttr(18.0)
        view = Gf.Matrix4d().SetLookAt(
            Gf.Vec3d(*CLIP_EYE), Gf.Vec3d(*CLIP_TARGET), Gf.Vec3d(0, 0, 1)
        )
        cam.AddTransformOp().Set(view.GetInverse())
        render_product = rep.create.render_product(CAMERA, CLIP_SIZE)
        annotator = rep.AnnotatorRegistry.get_annotator("rgb")
        annotator.attach(render_product)
        frames_dir = out_dir / "frames"
        frames_dir.mkdir(parents=True, exist_ok=True)
        clip = {"annotator": annotator, "dir": frames_dir, "count": 0}

    from PIL import Image

    if clip is not None:
        import omni.replicator.core as rep

    def capture() -> None:
        # Render without advancing the timeline (physics is stepped by SimulationManager),
        # as in standalone_examples/api/isaacsim.replicator.episode_recorder.
        rep.orchestrator.step(delta_time=0.0, pause_timeline=False)
        data = clip["annotator"].get_data()
        if data is None or getattr(data, "size", 0) == 0:
            return
        Image.fromarray(np.asarray(data)[:, :, :3]).save(clip["dir"] / f"{clip['count']:05d}.png")
        clip["count"] += 1

    steps = math.ceil(traj.duration / args.dt)
    capture_every = max(1, round(1 / (args.fps * args.dt)))
    results = {}
    for mi, mode in enumerate(args.modes):
        start = to_dofs(traj.start)
        robot.set_dof_positions(start)
        robot.set_dof_velocities(np.zeros_like(start))
        robot.set_dof_position_targets(start)
        robot.set_dof_velocity_targets(np.zeros_like(start))
        for _ in range(round(args.settle_s / args.dt)):
            SimulationManager.step(steps=1)
        commanded, measured, step_s, fk_err = [], [], [], []
        record = clip is not None and mi == 0
        for i in range(steps + 1):
            q_cmd, qd_cmd = traj.sample(i * args.dt)
            robot.set_dof_position_targets(to_dofs(q_cmd))
            if mode == "feedforward":
                robot.set_dof_velocity_targets(to_dofs(qd_cmd))
            s0 = time.perf_counter()
            SimulationManager.step(steps=1)
            step_s.append(time.perf_counter() - s0)
            q = from_dofs(robot.get_dof_positions())
            commanded.append(q_cmd)
            measured.append(q)
            if i % 30 == 0:  # FK check every 0.25 s
                pos = wrist_link.get_world_poses()[0].numpy()[0]
                local = wrist.position(q)
                expected = [local[k] + pick_place.MOUNT[k] for k in range(3)]
                fk_err.append(position_error(pos, expected))
            if record and i % capture_every == 0:
                capture()
        stats = tracking_stats(names, commanded, measured)
        results[mode] = {
            "joints": {n: {k: round(v, 6) for k, v in s.items()} for n, s in stats.items()},
            "worst_rms_deg": round(max(s["rms_deg"] for s in stats.values()), 4),
            "worst_max_deg": round(max(s["max_deg"] for s in stats.values()), 4),
            "fk_check_max_mm": round(1000 * max(fk_err), 3),
            "physics_step": summarize_ms(step_s),
        }
        r = results[mode]
        print(
            f"[cobot_trajectory] {mode}: worst RMS {r['worst_rms_deg']} deg, "
            f"max {r['worst_max_deg']} deg, FK check {r['fk_check_max_mm']} mm",
            flush=True,
        )

    metrics: dict[str, object] = {
        "task": "trajectory",
        "scene": str(args.scene),
        "open_s": round(open_s, 3),
        "dt": args.dt,
        "speed": args.speed,
        "duration_s": round(traj.duration, 3),
        "steps": steps + 1,
        "waypoints": [
            {
                "name": s.name,
                "t0": round(s.t0, 3),
                "move_s": round(s.duration, 3),
                "hold_s": s.hold_s,
            }
            for s in traj.segments
        ],
        "drives": {},
        "modes": results,
    }
    gains = robot.get_dof_gains()
    kp, kd = (g.numpy()[0] for g in gains)
    for k, n in enumerate(names):
        metrics["drives"][n] = {"stiffness": float(kp[order[k]]), "damping": float(kd[order[k]])}

    if clip is not None:
        mp4 = out_dir / "cobot_trajectory.mp4"
        ffmpeg = shutil.which("ffmpeg")
        if ffmpeg and clip["count"]:
            subprocess.run(
                [
                    ffmpeg,
                    "-y",
                    "-loglevel",
                    "error",
                    "-framerate",
                    str(args.fps),
                    "-i",
                    str(clip["dir"] / "%05d.png"),
                    "-c:v",
                    "libx264",
                    "-pix_fmt",
                    "yuv420p",
                    "-crf",
                    "20",
                    str(mp4),
                ],
                check=True,
            )
            metrics["clip"] = {"path": str(mp4), "frames": clip["count"], "fps": args.fps}
            if not args.keep_frames:
                shutil.rmtree(clip["dir"])
        else:
            metrics["clip"] = {"frames_dir": str(clip["dir"]), "frames": clip["count"]}
    return metrics


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    settings = get_settings().require("usd_root")
    media_root = None if args.out else settings.require("media_root").media_root
    out_dir = Path(resolve_out_dir(args.out, media_root, RUN_NAME, datetime.now()))

    from isaacsim import SimulationApp

    simulation_app = SimulationApp(app_config(settings))
    metrics = run(simulation_app, settings, args, out_dir)
    path = write_metrics(out_dir, metrics)
    print(f"[cobot_trajectory] -> {path}", flush=True)
    simulation_app.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
