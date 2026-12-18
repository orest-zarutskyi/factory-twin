"""Viewport frame time of USD assets: open each file, frame it with the perspective camera,
render, and record open time and frame statistics.

Run with Isaac Sim's Python:

    <ISAAC_SIM_ROOT>\\python.bat -m sim.runner.viewport_fps a.usd b.usd [--out <dir>]

All files are measured in one Kit session, in order, with the same camera framing (relative to
each asset's bounding box), so assets at different scales render the same picture.
Writes ``<out>/metrics.json`` (default ``<MEDIA_ROOT>/runs/viewport_fps/<timestamp>``).

APIs (Isaac Sim 6.2): ``isaacsim.core.experimental.utils.stage.open_stage``,
``isaacsim.core.rendering_manager.ViewportManager.{get_camera,set_camera_view}``
(``exts/isaacsim.core.rendering_manager/.../impl/viewport_manager.py``).
"""

from __future__ import annotations

import argparse
import math
import re
import sys
import time
from collections.abc import Sequence
from datetime import datetime
from pathlib import Path

from pipeline.config import get_settings
from sim.runner.kit import app_config
from sim.runner.metrics import resolve_out_dir, summarize_ms, write_metrics

RUN_NAME = "viewport_fps"
VIEW_DIR = (1.0, -1.2, 0.8)  # front-right, from above; Z-up


def frame_view(
    bbox_min: Sequence[float], bbox_max: Sequence[float], *, fov_deg: float = 40.0
) -> dict[str, object]:
    """Eye, target and clipping range that fit a bounding box in a ``fov_deg`` view cone."""
    center = [(a + b) / 2 for a, b in zip(bbox_min, bbox_max, strict=True)]
    radius = math.dist(bbox_min, bbox_max) / 2
    if radius <= 0:
        raise ValueError("empty bounding box")
    dist = radius / math.sin(math.radians(fov_deg) / 2)
    norm = math.hypot(*VIEW_DIR)
    eye = [c + d / norm * dist for c, d in zip(center, VIEW_DIR, strict=True)]
    return {
        "eye": eye,
        "target": center,
        "clipping_range": (max(dist - 2 * radius, dist * 0.01), dist + 2 * radius),
    }


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Viewport frame time of USD assets.")
    p.add_argument("usd", type=Path, nargs="+")
    p.add_argument("--frames", type=int, default=300)
    p.add_argument("--warmup", type=int, default=120, help="frames before measuring (shaders)")
    p.add_argument("--width", type=int, default=1920)
    p.add_argument("--height", type=int, default=1080)
    p.add_argument("--out", help="output dir (default: <MEDIA_ROOT>/runs/viewport_fps/<ts>)")
    p.add_argument("--baseline", action="store_true", help="also measure an empty stage first")
    p.add_argument(
        "--capture", action="store_true", help="save one viewport PNG per asset (local check)"
    )
    args = p.parse_args(argv)
    if args.frames < 1 or args.warmup < 0:
        p.error("--frames must be >= 1 and --warmup >= 0")
    return args


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    for path in args.usd:
        if not path.is_file():
            raise FileNotFoundError(path)
    settings = get_settings()
    media_root = None if args.out else settings.require("media_root").media_root
    out_dir = resolve_out_dir(args.out, media_root, RUN_NAME, datetime.now())

    from isaacsim import SimulationApp

    config = app_config(settings) | {"width": args.width, "height": args.height}
    simulation_app = SimulationApp(config)

    import carb.settings
    import isaacsim.core.experimental.utils.stage as stage_utils
    from isaacsim.core.rendering_manager import ViewportManager
    from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
    from pxr import Gf, Usd, UsdGeom, UsdLux

    settings_api = carb.settings.get_settings()

    def prepare_view(stage: Usd.Stage) -> None:
        """Same lighting and no overlays for every asset. The viewport grid is drawn in stage
        units, so it would differ between a mm and a m asset."""
        settings_api.set("/app/viewport/grid/enabled", False)
        for vp_id, vp in (settings_api.get("/persistent/app/viewport") or {}).items():
            if isinstance(vp, dict) and "guide" in vp:
                settings_api.set(f"/persistent/app/viewport/{vp_id}/guide/grid/visible", False)
                settings_api.set(f"/persistent/app/viewport/{vp_id}/guide/axis/visible", False)
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            UsdLux.DomeLight.Define(stage, "/BenchLights/Dome").CreateIntensityAttr(1000.0)
            sun = UsdLux.DistantLight.Define(stage, "/BenchLights/Sun")
            sun.CreateIntensityAttr(2500.0)
            sun.AddRotateXYZOp().Set(Gf.Vec3f(-45.0, 0.0, 30.0))

    def measure(label: str, stage: Usd.Stage, open_s: float, index: int) -> dict:
        entry: dict[str, object] = {"path": label, "open_s": round(open_s, 3)}
        prepare_view(stage)
        rng = (
            UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
            .ComputeWorldBound(stage.GetPseudoRoot())
            .ComputeAlignedRange()
        )
        if not rng.IsEmpty():
            view = frame_view(list(rng.GetMin()), list(rng.GetMax()))
            camera = ViewportManager.get_camera()
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                camera.GetClippingRangeAttr().Set(Gf.Vec2f(*view["clipping_range"]))
            ViewportManager.set_camera_view(camera, eye=view["eye"], target=view["target"])
            entry["meters_per_unit"] = UsdGeom.GetStageMetersPerUnit(stage)
            entry["camera"] = {k: [round(v, 4) for v in view[k]] for k in view}

        frame_s = []
        for _ in range(args.warmup + args.frames):
            f0 = time.perf_counter()
            simulation_app.update()
            frame_s.append(time.perf_counter() - f0)
        frame = summarize_ms(frame_s[args.warmup :])
        entry["warmup"] = summarize_ms(frame_s[: args.warmup]) if args.warmup else None
        entry["frame"] = frame
        entry["fps_mean"] = round(1000.0 / frame["mean_ms"], 1)

        if args.capture:
            stem = re.sub(r"[^A-Za-z0-9_]+", "_", Path(label).stem).strip("_")
            png = Path(out_dir) / f"{index:02d}_{stem}.png"
            png.parent.mkdir(parents=True, exist_ok=True)
            capture_viewport_to_file(get_active_viewport(), str(png))
            for _ in range(60):  # the capture completes on a later frame
                simulation_app.update()
                if png.is_file():
                    break
            entry["capture"] = str(png) if png.is_file() else None

        print(
            f"[viewport_fps] {Path(label).name}: open {open_s:.2f} s, "
            f"frame {frame['mean_ms']} ms (p95 {frame['p95_ms']}), {entry['fps_mean']} FPS",
            flush=True,
        )
        return entry

    results = []
    if args.baseline:
        t0 = time.perf_counter()
        stage = stage_utils.create_new_stage()
        simulation_app.update()
        results.append(measure("<empty stage>", stage, time.perf_counter() - t0, 0))
    for i, path in enumerate(args.usd, start=1):
        t0 = time.perf_counter()
        ok, stage = stage_utils.open_stage(str(path))
        if not ok:
            raise RuntimeError(f"cannot open {path}")
        simulation_app.update()
        results.append(measure(str(path), stage, time.perf_counter() - t0, i))

    metrics = {
        "run": RUN_NAME,
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "resolution": [args.width, args.height],
        "renderer": settings_api.get("/rtx/rendermode"),
        "frames": args.frames,
        "warmup_frames": args.warmup,
        "assets": results,
    }
    out = write_metrics(out_dir, metrics)
    print(f"[viewport_fps] metrics: {out}", flush=True)
    simulation_app.close()  # may terminate the process: everything is written above
    return 0


if __name__ == "__main__":
    sys.exit(main())
