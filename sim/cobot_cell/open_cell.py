"""Open the cell scene in Isaac Sim, headless or with a window (D1).

    <ISAAC_SIM_ROOT>\\python.bat -m sim.cobot_cell.open_cell [--gui] [--capture] [--out <dir>]

The search path for `@simready/...@` references comes from PXR_AR_DEFAULT_SEARCH_PATH in
`.env`. Kit's Omniverse resolver reads search paths from `omni.client`, so the script calls
`omni.client.add_default_search_path` before opening (`--resolver api`, default).
`--resolver env` only exports the variable, to check whether Kit honours it on its own.

Writes `metrics.json` (open time, prims, meshes, unresolved references, frame times) to
`<MEDIA_ROOT>/runs/open_cell/<timestamp>` or `--out`. `--capture` saves a viewport PNG there
(local check only: no public renders of the transformer, see docs/DATA_SOURCES.md).
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from collections.abc import Sequence
from datetime import datetime
from pathlib import Path

from pipeline.config import get_settings
from sim.cobot_cell.paths import SCENE, search_paths
from sim.runner.kit import app_config
from sim.runner.metrics import resolve_out_dir, summarize_ms, write_metrics

RUN_NAME = "open_cell"
# Isometric-ish view of the whole cell: eye and target in metres (Z-up).
VIEW_EYE = (6.5, -6.0, 4.5)
VIEW_TARGET = (0.0, -0.6, 0.6)


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--scene", type=Path, default=SCENE)
    p.add_argument("--gui", action="store_true", help="open a window instead of headless")
    p.add_argument("--resolver", choices=("api", "env"), default="api")
    p.add_argument("--frames", type=int, default=120)
    p.add_argument("--warmup", type=int, default=20)
    p.add_argument("--capture", action="store_true", help="save one viewport PNG (local check)")
    p.add_argument("--out", help="output dir (default: <MEDIA_ROOT>/runs/open_cell/<ts>)")
    return p.parse_args(argv)


def run(simulation_app, settings, args: argparse.Namespace, out_dir: Path) -> dict[str, object]:
    """Everything after SimulationApp started; also called by the J1 runner (task `open`)."""
    paths = search_paths(settings.ar_search_path)
    os.environ["PXR_AR_DEFAULT_SEARCH_PATH"] = os.pathsep.join(paths)

    import isaacsim.core.experimental.utils.stage as stage_utils
    import omni.client
    from isaacsim.core.rendering_manager import ViewportManager
    from pxr import Usd, UsdGeom

    from sim.cobot_cell.cell import unresolved_references, world_range, zones

    if args.resolver == "api":
        for p in paths:
            omni.client.add_default_search_path(p)

    t0 = time.perf_counter()
    ok, stage = stage_utils.open_stage(str(args.scene.resolve()))
    while stage_utils.is_stage_loading():
        simulation_app.update()
    open_s = time.perf_counter() - t0
    if not ok or stage is None:
        raise RuntimeError(f"could not open {args.scene}")

    prims = list(Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()))
    missing = unresolved_references(stage)
    transformer = world_range(stage, "/World/Assets/Transformer")
    metrics: dict[str, object] = {
        "task": "open",
        "scene": str(args.scene),
        "mode": "gui" if args.gui else "headless",
        "resolver": args.resolver,
        "search_paths": paths,
        "open_s": round(open_s, 3),
        "prims": len(prims),
        "meshes": sum(1 for p in prims if p.IsA(UsdGeom.Mesh)),
        "unresolved_references": missing,
        "zones": [z.__dict__ for z in zones(stage)],
        "transformer_bbox": None
        if transformer.IsEmpty()
        else [list(transformer.GetMin()), list(transformer.GetMax())],
    }

    ViewportManager.set_camera_view(ViewportManager.get_camera(), eye=VIEW_EYE, target=VIEW_TARGET)
    frame_s = []
    for _ in range(args.warmup + args.frames):
        f0 = time.perf_counter()
        simulation_app.update()
        frame_s.append(time.perf_counter() - f0)
    metrics["frame"] = summarize_ms(frame_s[args.warmup :])

    if args.capture:
        from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport

        png = Path(out_dir) / f"cell_{metrics['mode']}.png"
        png.parent.mkdir(parents=True, exist_ok=True)
        capture_viewport_to_file(get_active_viewport(), str(png))
        for _ in range(60):  # the capture completes on a later frame
            simulation_app.update()
            if png.is_file():
                break
        metrics["capture"] = str(png) if png.is_file() else None
    return metrics


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    settings = get_settings()
    media_root = None if args.out else settings.require("media_root").media_root
    out_dir = Path(resolve_out_dir(args.out, media_root, RUN_NAME, datetime.now()))

    t0 = time.perf_counter()
    from isaacsim import SimulationApp

    simulation_app = SimulationApp(app_config(settings, headless=not args.gui))
    startup_s = time.perf_counter() - t0
    metrics = run(simulation_app, settings, args, out_dir)
    metrics["startup_s"] = round(startup_s, 2)
    missing = metrics["unresolved_references"]
    open_s = metrics["open_s"]
    path = write_metrics(out_dir, metrics)
    print(
        f"[open_cell] {metrics['mode']}: open {open_s:.2f} s, {metrics['meshes']} meshes, "
        f"unresolved {missing or 'none'}, frame p50 {metrics['frame']['p50_ms']} ms -> {path}",
        flush=True,
    )
    simulation_app.close()
    return 0 if not missing else 1


if __name__ == "__main__":
    sys.exit(main())
