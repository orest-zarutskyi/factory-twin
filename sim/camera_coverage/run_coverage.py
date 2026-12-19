"""Measure camera coverage of the cell zones with PhysX raycasts (E1).

    <ISAAC_SIM_ROOT>\\python.bat -m sim.camera_coverage.run_coverage [--sets NAME ...] [--views]

1. Opens `scenes/cell.usda`, starts physics (colliders: floor, table top, pedestal, transformer
   from B2, robot links), and puts the cobot in its home pose.
2. Samples the floor plan on a grid; a downward raycast finds the first surface at each point.
3. For each camera set from `cameras.toml`: a raycast from each camera to each sample decides
   line of sight (`coverage.evaluate`); per-zone coverage goes to `metrics.json` and a top-down
   heatmap PNG per set.
4. `--views` also renders each camera's image (Replicator render product), to check placement.
   Local only: no public images of the transformer yet (docs/DATA_SOURCES.md).

APIs (Isaac Sim 6.2): `omni.physx.get_physx_scene_query_interface().raycast_closest(origin,
dir, distance) -> dict(hit, position, normal, distance, collision)`,
`isaacsim.core.simulation_manager.SimulationManager`,
`isaacsim.core.experimental.prims.Articulation`.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from collections.abc import Sequence
from datetime import datetime
from pathlib import Path

from pipeline.config import get_settings
from sim.camera_coverage.coverage import (
    Sample,
    evaluate,
    grid,
    heatmap_rgb,
    load_config,
    norm,
    sub,
    unit,
    write_png,
    zone_stats,
)
from sim.cobot_cell.paths import SCENE, search_paths
from sim.runner.kit import app_config
from sim.runner.metrics import resolve_out_dir, write_metrics

RUN_NAME = "camera_coverage"
CONFIG = Path(__file__).with_name("cameras.toml")
COBOT = "/World/Assets/Cobot/UR10e"
SKY = 5.0  # downward rays start this high (m)
# The ray to a sample ends on the sample's own surface; a hit this close to the sample counts
# as reaching it (grid points on an edge can land a little off the surface).
REACH_TOL = 0.02


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--scene", type=Path, default=SCENE)
    p.add_argument("--config", type=Path, default=CONFIG)
    p.add_argument("--sets", nargs="*", help="camera sets to evaluate (default: all)")
    p.add_argument("--step", type=float, help="grid step in metres (default: from config)")
    p.add_argument("--views", action="store_true", help="render each camera's view (local)")
    p.add_argument("--out", help="output dir (default: <MEDIA_ROOT>/runs/camera_coverage/<ts>)")
    return p.parse_args(argv)


def run(simulation_app, settings, args: argparse.Namespace, out_dir: Path) -> dict[str, object]:
    """Everything after SimulationApp started; also called by the J1 runner."""
    from isaacsim.core.simulation_manager import SimulationManager
    from omni.physx import get_physx_scene_query_interface

    from sim.cobot_cell.cell import zones
    from sim.runner.kit_stage import open_scene

    config = load_config(args.config)
    step = args.step or config.step_m
    sets = [config.camera_set(n) for n in args.sets] if args.sets else list(config.sets)

    stage, open_s = open_scene(simulation_app, args.scene, search_paths(settings.ar_search_path))
    cell_zones = zones(stage)

    SimulationManager.setup_simulation(dt=1 / 120)
    SimulationManager.initialize_physics()
    robot_pose = put_robot_home(stage)
    query = get_physx_scene_query_interface()

    t0 = time.perf_counter()
    x0, x1, y0, y1 = config.floor
    nx, ny = round((x1 - x0) / step), round((y1 - y0) / step)
    samples: list[Sample] = []
    for i, j, x, y in grid(x0, x1, y0, y1, step):
        hit = query.raycast_closest((x, y, SKY), (0.0, 0.0, -1.0), SKY + 1.0)
        if not hit.get("hit"):
            continue
        point = tuple(float(c) for c in hit["position"])
        normal = tuple(float(c) for c in hit["normal"])
        inside = tuple(z.name for z in cell_zones if z.contains(x, y))
        samples.append(Sample(i, j, point, normal, inside))
    surface_s = time.perf_counter() - t0

    rays = 0

    def clear(origin, point) -> bool:
        nonlocal rays
        rays += 1
        d = sub(point, origin)
        dist = norm(d)
        hit = query.raycast_closest(tuple(origin), unit(d), dist + 0.1)
        return not hit.get("hit") or float(hit["distance"]) >= dist - REACH_TOL

    results = {}
    rects = {z.name: (z.min_xy[0], z.max_xy[0], z.min_xy[1], z.max_xy[1]) for z in cell_zones}
    for cam_set in sets:
        t0 = time.perf_counter()
        evaluate(samples, cam_set.cameras, clear)
        eval_s = time.perf_counter() - t0
        stats = zone_stats(
            samples, [z.name for z in cell_zones], cam_set.cameras, config.min_px_per_m
        )
        img = heatmap_rgb(
            samples,
            nx,
            ny,
            config.min_px_per_m,
            zone_rects=rects,
            cameras=cam_set.cameras,
            origin=(x0, y0),
            step=step,
        )
        png = write_png(out_dir / f"heatmap_{cam_set.name}.png", img)
        results[cam_set.name] = {
            "note": cam_set.note,
            "cameras": [
                {
                    "name": c.name,
                    "position": list(c.position),
                    "target": list(c.target),
                    "hfov_deg": c.hfov_deg,
                    "vfov_deg": round(c.vfov_deg, 2),
                    "resolution": [c.width, c.height],
                }
                for c in cam_set.cameras
            ],
            "zones": stats,
            "heatmap": str(png),
            "eval_s": round(eval_s, 2),
        }
        summary = ", ".join(
            f"{z} {s['covered_pct']}% ({s['covered_at_res_pct']}% at res)" for z, s in stats.items()
        )
        print(f"[coverage] {cam_set.name}: {summary}", flush=True)

    metrics: dict[str, object] = {
        "task": "coverage",
        "scene": str(args.scene),
        "config": str(args.config),
        "open_s": round(open_s, 3),
        "robot_pose": robot_pose,
        "grid": {"step_m": step, "nx": nx, "ny": ny, "samples": len(samples)},
        "min_px_per_m": config.min_px_per_m,
        "zones": [z.__dict__ for z in cell_zones],
        "surface_s": round(surface_s, 2),
        "rays": rays,
        "sets": results,
    }
    if args.views:
        metrics["views"] = render_views(simulation_app, stage, sets, out_dir)
    return metrics


def put_robot_home(stage) -> str | None:
    """Physics must be initialized. Returns "home", or None when the scene has no cobot."""
    if not stage.GetPrimAtPath(COBOT):
        return None
    import numpy as np
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.simulation_manager import SimulationManager

    from sim.cobot_cell import pick_place

    robot = Articulation(COBOT)
    names = list(robot.dof_names)
    home = dict(zip(names, pick_place.HOME, strict=False))
    q = np.array([[home.get(n, 0.0) for n in names]], dtype=np.float32)
    robot.set_dof_positions(q)
    robot.set_dof_position_targets(q)
    SimulationManager.step(steps=2)
    return "home"


def define_camera(stage, path: str, cam):
    """A USD camera with the pose and field of view of a coverage `Camera`."""
    from pxr import Gf, UsdGeom

    usd_cam = UsdGeom.Camera.Define(stage, path)
    # USD keeps apertures and focal length in the same unit; only the ratio sets the FOV.
    aperture = 36.0
    usd_cam.CreateHorizontalApertureAttr(aperture)
    usd_cam.CreateVerticalApertureAttr(aperture * cam.height / cam.width)
    usd_cam.CreateFocalLengthAttr(aperture / 2 / math.tan(math.radians(cam.hfov_deg) / 2))
    usd_cam.CreateClippingRangeAttr((0.05, 100.0))
    eye, target, up = Gf.Vec3d(*cam.position), Gf.Vec3d(*cam.target), Gf.Vec3d(0, 0, 1)
    view = Gf.Matrix4d().SetLookAt(eye, target, up)
    usd_cam.AddTransformOp().Set(view.GetInverse())
    return usd_cam


def render_views(simulation_app, stage, sets, out_dir: Path) -> dict[str, str]:
    import numpy as np
    import omni.replicator.core as rep
    from PIL import Image

    done = {}
    for cam_set in sets:
        for cam in cam_set.cameras:
            if cam.name in done:
                continue
            path = f"/World/CoverageCameras/{cam.name}"
            define_camera(stage, path, cam)
            rp = rep.create.render_product(path, (cam.width // 2, cam.height // 2))
            annotator = rep.AnnotatorRegistry.get_annotator("rgb")
            annotator.attach(rp)
            data = None
            for _ in range(10):
                rep.orchestrator.step(delta_time=0.0, pause_timeline=False)
                data = annotator.get_data()
                if data is not None and getattr(data, "size", 0):
                    break
            png = out_dir / f"view_{cam.name}.png"
            Image.fromarray(np.asarray(data)[:, :, :3]).save(png)
            annotator.detach()
            done[cam.name] = str(png)
    return done


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    settings = get_settings()
    media_root = None if args.out else settings.require("media_root").media_root
    out_dir = Path(resolve_out_dir(args.out, media_root, RUN_NAME, datetime.now()))

    from isaacsim import SimulationApp

    simulation_app = SimulationApp(app_config(settings))
    metrics = run(simulation_app, settings, args, out_dir)
    path = write_metrics(out_dir, metrics)
    print(f"[coverage] -> {path}", flush=True)
    simulation_app.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
