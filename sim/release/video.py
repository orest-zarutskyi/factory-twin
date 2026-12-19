"""The v0.1 video (R0.1): shot list, captions and ffmpeg commands. Pure: no Kit, no PIL.

`make_video.py` renders the shots in Isaac Sim and draws the cards; this module decides what
goes where, so the structure is testable in the repo venv.

Two versions differ only in the transformer:
- `placeholder`: `scenes/cell_public.usda`, primitive stand-in, safe to publish now;
- `cad`: `scenes/cell.usda`, the GrabCAD model, publish only once the author's written
  permission is recorded in docs/DATA_SOURCES.md.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

from sim.cobot_cell.paths import SCENE

FPS = 30
SIZE = (1920, 1080)
REPO_URL = "github.com/orest-zarutskyi/factory-twin"

SCENES = {
    "placeholder": SCENE.parent / "cell_public.usda",
    "cad": SCENE,
}

# Orbit of the whole cell (D1 shot): centre, radius, height (m), start angle (deg).
ORBIT_CENTER = (0.0, -0.7, 0.7)
ORBIT_RADIUS = 6.8
ORBIT_HEIGHT = 3.9
ORBIT_START_DEG = -50.0
ORBIT_SWEEP_DEG = 120.0

# Fixed cameras for the pick-and-place shots: (eye, target).
HERO_VIEW = ((3.1, -3.7, 2.6), (0.4, -0.9, 1.15))
SIDE_VIEW = ((-2.6, -3.9, 2.2), (0.3, -1.2, 1.1))


@dataclass(frozen=True)
class Shot:
    name: str
    kind: str  # "card" (still image) or "frames" (rendered sequence)
    seconds: float
    caption: str = ""


def credits(model: str) -> list[str]:
    lines = ["UR10e: Universal Robots ROS 2 Description 3.6.1 (BSD-3-Clause). No UR endorsement."]
    if model == "cad":
        lines.insert(0, 'Transformer model: "Transformador Trifásico" by Patrick, GrabCAD')
    else:
        lines.insert(0, "Transformer: primitive placeholder geometry (same size as the CAD model)")
    return lines


def shot_list(model: str, trajectory_s: float, rms_deg: float | None) -> list[Shot]:
    """The video, in order. `trajectory_s` is the pick-and-place length (the three cobot shots)."""
    if model not in SCENES:
        raise ValueError(f"model must be one of {sorted(SCENES)}")
    rms = f"worst-joint tracking RMS {rms_deg:.2f}°" if rms_deg is not None else "joint tracking"
    return [
        Shot("title", "card", 4.0),
        Shot(
            "orbit",
            "frames",
            12.0,
            "D1 · The cell in OpenUSD: layout, lighting and assets as layers, found by search path",
        ),
        Shot(
            "hero",
            "frames",
            trajectory_s,
            "D2 · UR10e from URDF (xacro → URDF → USD), scripted pick-and-place in PhysX",
        ),
        Shot(
            "side",
            "frames",
            trajectory_s,
            f"D2 · Joint-space quintic trajectory, {rms} with velocity feed-forward",
        ),
        Shot(
            "cameras",
            "frames",
            trajectory_s,
            "E1 · Four cameras from config, the views coverage is computed for",
        ),
        Shot("coverage", "card", 9.0),
        Shot("runner", "card", 6.0),
        Shot("end", "card", 5.0),
    ]


def total_seconds(shots: list[Shot]) -> float:
    return sum(s.seconds for s in shots)


def orbit_eye(t: float, duration: float) -> tuple[float, float, float]:
    """Camera position on the orbit at time t (eased start and stop)."""
    s = min(max(t / duration, 0.0), 1.0)
    s = 0.5 - 0.5 * math.cos(math.pi * s)
    a = math.radians(ORBIT_START_DEG + ORBIT_SWEEP_DEG * s)
    cx, cy, _ = ORBIT_CENTER
    return (cx + ORBIT_RADIUS * math.cos(a), cy + ORBIT_RADIUS * math.sin(a), ORBIT_HEIGHT)


def clip_command(ffmpeg: str, shot: Shot, src: Path, overlay: Path | None, out: Path) -> list[str]:
    """One shot -> an H.264 clip with the same format as every other clip (concat-safe)."""
    w, h = SIZE
    fade = f"fade=t=in:st=0:d=0.4,fade=t=out:st={max(0.0, shot.seconds - 0.4):.2f}:d=0.4"
    base = f"scale={w}:{h}:force_original_aspect_ratio=decrease,pad={w}:{h}:(ow-iw)/2:(oh-ih)/2"
    if shot.kind == "card":
        inputs = ["-loop", "1", "-framerate", str(FPS), "-t", f"{shot.seconds:.3f}", "-i", str(src)]
    else:
        inputs = ["-framerate", str(FPS), "-i", str(src / "%05d.png")]
    if overlay is not None:
        inputs += ["-i", str(overlay)]
        graph = f"[0:v]{base}[b];[b][1:v]overlay=0:0,{fade},format=yuv420p[v]"
    else:
        graph = f"[0:v]{base},{fade},format=yuv420p[v]"
    return [
        ffmpeg, "-y", "-loglevel", "error", *inputs,
        "-filter_complex", graph, "-map", "[v]",
        "-t", f"{shot.seconds:.3f}", "-r", str(FPS),
        "-c:v", "libx264", "-preset", "medium", "-crf", "18", "-pix_fmt", "yuv420p",
        str(out),
    ]  # fmt: skip


def concat_command(ffmpeg: str, list_file: Path, out: Path) -> list[str]:
    return [
        ffmpeg, "-y", "-loglevel", "error", "-f", "concat", "-safe", "0",
        "-i", str(list_file), "-c", "copy", "-movflags", "+faststart", str(out),
    ]  # fmt: skip


def concat_list(clips: list[Path]) -> str:
    return "".join(f"file '{c.as_posix()}'\n" for c in clips)


# The J1 card: the deliberate-change experiment recorded in sim/runner/README.md (cam_ws lowered
# from 3.0 m to 2.2 m), shortened to the lines that matter.
_FAILED = (
    ("Aisle.redundant_pct", "FAIL", "85.12", "75.88 +-0.5"),
    ("Assembly.covered_at_res_pct", "FAIL", "94.12", "95.37 +-0.5"),
    ("Assembly.redundant_pct", "FAIL", "90.06", "90.67 +-0.5"),
    ("Assembly.best_px_per_m_p50", "FAIL", "140.6", "153.6 +-2%"),
    ("Workstation.best_px_per_m_p50", "FAIL", "406.3", "348.1 +-2%"),
    ("Assembly.covered_pct", "ok", "99.88", "99.88 +-0.5"),
)
RUNNER_LINES = (
    "> python.bat -m sim.runner.run --task coverage --config cameras_moved.toml",
    "[run] coverage: ok in 2.6 s -> metrics.json",
    "",
    "> python -m sim.runner.regress metrics.json",
    f"{'check: proposed_4 zone':<31} {'result':<7} {'current':>8}  expected",
    *(f"{c:<31} {r:<7} {v:>8}  {e}" for c, r, v, e in _FAILED),
    "21/26 checks pass  ->  exit code 1",
)
