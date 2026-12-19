"""Single headless entry point for the cell tasks (J1).

    <ISAAC_SIM_ROOT>\\python.bat -m sim.runner.run --scene scenes/cell.usda --task coverage \\
        --out <dir>

Tasks: `open` (D1: open the scene, prims, references, frame times), `coverage` (E1),
`trajectory` (D2). Arguments after the runner's own go to the task, e.g.
`--task coverage --sets baseline_2` or `--task trajectory --modes feedforward`.

Writes `<out>/metrics.json` in the `factory-twin.run/1` envelope (`sim/runner/schema.py`).
Exit code: 0 ok, 1 task failed (the envelope is still written, with `status: failed`).
Compare a run with a committed baseline: `python -m sim.runner.regress <out>/metrics.json`.
"""

from __future__ import annotations

import argparse
import importlib
import platform
import subprocess
import sys
import time
import traceback
from collections.abc import Sequence
from datetime import datetime
from pathlib import Path

from pipeline.config import get_settings
from sim.cobot_cell.paths import REPO, SCENE
from sim.runner.kit import app_config
from sim.runner.metrics import resolve_out_dir, write_metrics
from sim.runner.schema import SCHEMA_ID, TASKS, validate

# task -> module with parse_args(argv) and run(simulation_app, settings, args, out_dir)
TASK_MODULES = {
    "open": "sim.cobot_cell.open_cell",
    "coverage": "sim.camera_coverage.run_coverage",
    "trajectory": "sim.cobot_cell.cobot_trajectory",
    "capture": "sim.camera_coverage.run_capture",
}
assert set(TASK_MODULES) == set(TASKS)


def parse_args(argv: Sequence[str] | None = None) -> tuple[argparse.Namespace, list[str]]:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--task", choices=TASKS, required=True)
    p.add_argument("--scene", type=Path, default=SCENE)
    p.add_argument("--out", help="output dir (default: <MEDIA_ROOT>/runs/run_<task>/<ts>)")
    return p.parse_known_args(argv)


def scene_label(scene: Path) -> str:
    """Repo-relative POSIX path when the scene is inside the repo (stable across machines)."""
    try:
        return Path(scene).resolve().relative_to(REPO).as_posix()
    except ValueError:
        return str(scene)


def isaac_version(root: Path | None) -> str | None:
    if root is None:
        return None
    version = Path(root) / "VERSION"
    return version.read_text(encoding="utf-8").strip() if version.is_file() else None


def git_state(repo: Path = REPO) -> tuple[str | None, bool | None]:
    try:
        head = subprocess.run(
            ["git", "rev-parse", "HEAD"], cwd=repo, capture_output=True, text=True, check=True
        ).stdout.strip()
        dirty = subprocess.run(
            ["git", "status", "--porcelain"], cwd=repo, capture_output=True, text=True, check=True
        ).stdout.strip()
        return head, bool(dirty)
    except (OSError, subprocess.CalledProcessError):
        return None, None


def envelope(
    task: str,
    scene: Path,
    started: datetime,
    metrics: dict,
    timings: dict[str, float],
    env: dict[str, object],
    error: str | None = None,
) -> dict[str, object]:
    doc: dict[str, object] = {
        "schema": SCHEMA_ID,
        "task": task,
        "scene": scene_label(scene),
        "started": started.isoformat(timespec="seconds"),
        "status": "failed" if error else "ok",
        "timings": {k: round(v, 3) for k, v in timings.items()},
        "env": dict(env),
        "metrics": metrics,
    }
    if error:
        doc["error"] = error
    return doc


def main(argv: Sequence[str] | None = None) -> int:
    args, rest = parse_args(argv)
    module = importlib.import_module(TASK_MODULES[args.task])
    task_args = module.parse_args([*rest, "--scene", str(args.scene)])
    settings = get_settings()
    media_root = None if args.out else settings.require("media_root").media_root
    out_dir = Path(resolve_out_dir(args.out, media_root, f"run_{args.task}", datetime.now()))
    head, dirty = git_state()
    env = {
        "isaac_sim": isaac_version(settings.isaac_sim_root),
        "python": platform.python_version(),
        "platform": platform.platform(),
        "git": head,
        "dirty": dirty,
    }

    started, t0 = datetime.now(), time.perf_counter()
    from isaacsim import SimulationApp

    simulation_app = SimulationApp(app_config(settings))
    startup_s = time.perf_counter() - t0

    error, metrics = None, {}
    t1 = time.perf_counter()
    try:
        metrics = module.run(simulation_app, settings, task_args, out_dir)
        missing = metrics.get("unresolved_references")
        if missing:
            error = f"unresolved references: {missing}"
    except Exception:  # noqa: BLE001 - report any task failure in the envelope
        error = traceback.format_exc(limit=5)
    task_s = time.perf_counter() - t1
    doc = envelope(
        args.task,
        args.scene,
        started,
        metrics,
        {"startup_s": startup_s, "task_s": task_s, "total_s": time.perf_counter() - t0},
        env,
        error,
    )
    problems = validate(doc)
    if problems:
        raise AssertionError(f"metrics envelope invalid: {problems}")
    path = write_metrics(out_dir, doc)
    print(f"[run] {args.task}: {doc['status']} in {task_s:.1f} s -> {path}", flush=True)
    if error:
        print(error, file=sys.stderr, flush=True)
    simulation_app.close()
    return 1 if error else 0


if __name__ == "__main__":
    sys.exit(main())
