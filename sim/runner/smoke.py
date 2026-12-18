"""F0.1 smoke test: start Isaac Sim, build a minimal stage, step it, record timings.

Run with Isaac Sim's Python (not the repo venv):

    D:\\apps\\nvidia\\isaac-sim-6.2.0\\python.bat -m sim.runner.smoke --out <dir> [--gui]

Writes ``<out>/metrics.json``. Kit modules are imported only after ``SimulationApp`` starts,
as Isaac Sim requires; argument parsing and metric math stay importable without Kit.

APIs (Isaac Sim 6.2, Experimental core API), as used in
``standalone_examples/tutorials/getting_started/getting_started.py``:
``isaacsim.SimulationApp``, ``isaacsim.core.experimental.utils.{stage,app}``,
``isaacsim.core.experimental.objects.GroundPlane``,
``isaacsim.core.simulation_manager.SimulationManager``,
``isaacsim.core.rendering_manager.RenderingManager``.
"""

from __future__ import annotations

import argparse
import platform
import subprocess
import sys
import time
from collections.abc import Sequence
from datetime import datetime

from pipeline.config import get_settings
from sim.runner.kit import app_config
from sim.runner.metrics import resolve_out_dir, summarize_ms, write_metrics

RUN_NAME = "smoke"


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--gui", action="store_true", help="open the Isaac Sim window")
    p.add_argument("--frames", type=int, default=300, help="frames to step (default: 300)")
    p.add_argument(
        "--warmup",
        type=int,
        default=10,
        help="extra frames stepped first and reported separately (RTX warm-up spikes)",
    )
    p.add_argument("--physics-dt", type=float, default=1.0 / 60.0, help="physics step in s")
    p.add_argument("--out", help="output dir (default: <MEDIA_ROOT>/runs/smoke/<timestamp>)")
    args = p.parse_args(argv)
    if args.frames < 1:
        p.error("--frames must be >= 1")
    if args.warmup < 0:
        p.error("--warmup must be >= 0")
    return args


def query_gpu() -> dict[str, str]:
    """GPU name, VRAM and driver from nvidia-smi; empty dict if unavailable."""
    try:
        out = subprocess.run(
            [
                "nvidia-smi",
                "--query-gpu=name,memory.total,driver_version",
                "--format=csv,noheader",
            ],
            capture_output=True,
            text=True,
            check=True,
            timeout=10,
        ).stdout.splitlines()[0]
    except (OSError, subprocess.SubprocessError, IndexError):
        return {}
    name, vram, driver = (x.strip() for x in out.split(","))
    return {"name": name, "vram": vram, "driver": driver}


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    # Resolve the output dir before the slow Kit startup, so config errors fail fast.
    settings = get_settings()
    media_root = None if args.out else settings.require("media_root").media_root
    out_dir = resolve_out_dir(args.out, media_root, RUN_NAME, datetime.now())

    t0 = time.perf_counter()
    from isaacsim import SimulationApp

    simulation_app = SimulationApp(app_config(settings, headless=not args.gui))
    startup_s = time.perf_counter() - t0

    # Kit-dependent imports must follow SimulationApp().
    import isaacsim.core.experimental.utils.app as app_utils
    import isaacsim.core.experimental.utils.stage as stage_utils
    import omni.kit.app
    from isaacsim.core.experimental.objects import GroundPlane
    from isaacsim.core.rendering_manager import RenderingManager
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.core.version import get_version
    from pxr import Usd

    t1 = time.perf_counter()
    stage_utils.create_new_stage()
    GroundPlane("/World/GroundPlane", positions=[0.0, 0.0, 0.0])
    SimulationManager.set_physics_dt(args.physics_dt)
    app_utils.play()
    simulation_app.update()  # first update after play initializes physics
    stage_setup_s = time.perf_counter() - t1

    frame_s: list[float] = []
    physics_s: list[float] = []
    for _ in range(args.warmup + args.frames):
        f0 = time.perf_counter()
        SimulationManager.step()
        f1 = time.perf_counter()
        RenderingManager.render()
        simulation_app.update()
        frame_s.append(time.perf_counter() - f0)
        physics_s.append(f1 - f0)
    app_utils.stop()
    warm = args.warmup

    kit = omni.kit.app.get_app()
    isaac = get_version()  # (core, pre_release, major, minor, patch, ..., build)
    metrics = {
        "run": RUN_NAME,
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "headless": not args.gui,
        "frames": args.frames,
        "physics_dt_s": args.physics_dt,
        "startup_s": round(startup_s, 3),
        "stage_setup_s": round(stage_setup_s, 3),
        "warmup_frames": warm,
        "warmup": summarize_ms(frame_s[:warm]) if warm else None,
        "frame": summarize_ms(frame_s[warm:]),
        "physics_step": summarize_ms(physics_s[warm:]),
        "versions": {
            "isaac_sim": f"{isaac[0]}-{isaac[1]}" if isaac[1] else isaac[0],
            "kit": kit.get_kit_version(),
            "usd": ".".join(str(v) for v in Usd.GetVersion()),
            "python": platform.python_version(),
        },
        "gpu": query_gpu(),
    }
    path = write_metrics(out_dir, metrics)
    print(f"[smoke] metrics: {path}", flush=True)
    print(
        f"[smoke] startup {metrics['startup_s']} s, "
        f"frame mean {metrics['frame']['mean_ms']} ms, "
        f"p95 {metrics['frame']['p95_ms']} ms",
        flush=True,
    )

    # close() may terminate the process, so everything is written before it.
    simulation_app.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
