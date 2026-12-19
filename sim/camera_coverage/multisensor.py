"""E2: an RGB-D camera and an RTX lidar captured on one simulation clock. Pure: no Kit.

`run_capture.py` records the frames in Isaac Sim; the checks live here so they are tested in
the repo venv (no numpy there, so plain Python; a 20k-point scan takes well under a second).

Two checks:
- timing: every camera frame is stamped with the render's reference time and every lidar scan
  with its start/end time. They must match the simulation clock, and each camera frame must
  have a lidar scan within half a scan period;
- geometry: lidar points projected into the depth camera must land where the depth image says
  the surface is. That checks both sensors and both poses at once.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass, replace
from pathlib import Path

from sim.camera_coverage.coverage import Camera, dot, sub

# The default rotary lidar sees only +-15 deg vertically: mounted level it misses everything
# near the floor. So it sits on a 2.4 m post in the south-west corner, tilted 25 deg down
# towards the cell: on that side the scan covers -40..-10 deg, which takes in the workstation
# top, the robot and the transformer; the far side of the rotation looks up and returns nothing.
LIDAR_POSITION = (-2.6, -2.7, 2.4)
LIDAR_TARGET = (0.3, -1.0, 0.8)
LIDAR_TILT_DEG = 25.0
# The depth camera is the E1 workstation camera, rendered at half resolution.
DEPTH_CAMERA = "cam_ws"
DEPTH_SCALE = 0.5
# A lidar point agrees with the depth image when the two ranges differ by less than this.
AGREE_M = 0.02


@dataclass(frozen=True)
class Frame:
    """One camera frame: simulation time when it was read, render reference time."""

    sim_s: float
    ref_s: float | None


@dataclass(frozen=True)
class Scan:
    """One completed lidar scan: when it was read, and its first and last return times."""

    received_s: float
    start_s: float
    end_s: float
    points: int


def tilt_quaternion(
    position: Sequence[float], target: Sequence[float], tilt_deg: float
) -> tuple[float, float, float, float]:
    """World orientation (w, x, y, z) that dips the lidar's horizontal plane towards `target`.

    Rotation about the horizontal axis k = (-sin a, cos a, 0), where a is the azimuth to the
    target: a positive angle turns the direction (cos a, sin a, 0) down (k x d = -z).
    """
    a = math.atan2(target[1] - position[1], target[0] - position[0])
    h = math.radians(tilt_deg) / 2
    return (math.cos(h), -math.sin(a) * math.sin(h), math.cos(a) * math.sin(h), 0.0)


def rotate(q: Sequence[float], v: Sequence[float]) -> tuple[float, float, float]:
    """Rotate vector v by unit quaternion q = (w, x, y, z)."""
    w, x, y, z = q
    # v' = v + 2 w (u x v) + 2 u x (u x v), u = (x, y, z)
    ux = (y * v[2] - z * v[1], z * v[0] - x * v[2], x * v[1] - y * v[0])
    uux = (y * ux[2] - z * ux[1], z * ux[0] - x * ux[2], x * ux[1] - y * ux[0])
    return tuple(v[i] + 2 * w * ux[i] + 2 * uux[i] for i in range(3))


def depth_camera(camera: Camera, scale: float = DEPTH_SCALE) -> Camera:
    return replace(camera, width=round(camera.width * scale), height=round(camera.height * scale))


def _median(values: Sequence[float]) -> float:
    s = sorted(values)
    n = len(s)
    if not n:
        return float("nan")
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


def percentile(values: Sequence[float], q: float) -> float:
    s = sorted(values)
    if not s:
        return float("nan")
    k = (len(s) - 1) * q / 100
    lo, hi = math.floor(k), math.ceil(k)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def camera_timing(frames: Sequence[Frame], dt: float) -> dict[str, float | int]:
    """Reference time vs simulation time per camera frame. `dt` is one app frame (s).

    The first frames after play carry no reference time, and a frame or two can be stamped
    one app frame ahead while the renderer settles; `settled_after_frame` is the first frame
    from which every stamp equals the simulation time.
    """
    tol = 1e-6
    offsets = [None if f.ref_s is None else f.ref_s - f.sim_s for f in frames]
    off = [o for o in offsets if o is not None]
    settled = 0
    for i, o in enumerate(offsets):
        if o is None or abs(o) >= tol:
            settled = i + 1
    after = [f.ref_s for f in frames[settled:]]
    return {
        "frames": len(frames),
        "stamped": len(off),
        "exact": sum(abs(o) < tol for o in off),
        "max_abs_offset_ms": round(1000 * max((abs(o) for o in off), default=0.0), 3),
        "max_offset_frames": round(max((abs(o) for o in off), default=0.0) / dt, 2),
        "settled_after_frame": settled,
        "monotonic_after_settle": all(b > a for a, b in zip(after, after[1:], strict=False)),
    }


def lidar_timing(scans: Sequence[Scan]) -> dict[str, float | int]:
    periods = [b.end_s - a.end_s for a, b in zip(scans, scans[1:], strict=False)]
    latency = [s.received_s - s.end_s for s in scans]
    return {
        "scans": len(scans),
        "points_median": int(_median([s.points for s in scans])) if scans else 0,
        "period_ms_median": round(1000 * _median(periods), 3) if periods else None,
        "period_ms_max_dev": round(1000 * max(abs(p - _median(periods)) for p in periods), 3)
        if periods
        else None,
        "latency_ms_max": round(1000 * max(latency), 3) if latency else None,
        "latency_ms_min": round(1000 * min(latency), 3) if latency else None,
    }


def pair(frames: Sequence[Frame], scans: Sequence[Scan]) -> dict[str, float | int]:
    """For each stamped camera frame, the nearest lidar scan by scan end time."""
    ends = [s.end_s for s in scans]
    gaps = []
    for f in frames:
        if f.ref_s is None or not ends:
            continue
        gaps.append(min(abs(f.ref_s - e) for e in ends))
    periods = [b - a for a, b in zip(ends, ends[1:], strict=False)]
    half = 0.5 * _median(periods) if periods else float("inf")
    return {
        "pairs": len(gaps),
        "max_gap_ms": round(1000 * max(gaps), 3) if gaps else None,
        "within_half_period": sum(g <= half + 1e-9 for g in gaps),
    }


def lidar_vs_depth(
    points: Iterable[Sequence[float]],
    camera: Camera,
    depth_at: Callable[[int, int], float],
    agree_m: float = AGREE_M,
) -> dict[str, float | int]:
    """Project world-frame lidar points into `camera`, compare with its depth image.

    `depth_at(u, v)` is the distance to the image plane at pixel column u, row v (m), as the
    `distance_to_image_plane` annotator gives it. Points behind the camera, outside the image,
    or where the depth is missing/infinite are skipped.
    """
    forward, _, _ = camera.basis()
    errors = []
    for p in points:
        uv = camera.pixel(p)
        if uv is None:
            continue
        u, v = int(uv[0]), int(uv[1])
        if not (0 <= u < camera.width and 0 <= v < camera.height):
            continue
        d = depth_at(u, v)
        if d is None or not math.isfinite(d) or d <= 0:
            continue
        z = dot(sub(p, camera.position), forward)
        errors.append(z - d)
    n = len(errors)
    # The sensors look from different places: a point the lidar hits can be hidden from the
    # camera by something in front of it (error > 0: behind the depth surface). That is not a
    # disagreement. A lidar point well *in front of* the surface the camera sees (error < 0)
    # is one: something is where the camera sees empty space.
    agree = [e for e in errors if abs(e) < agree_m]
    occluded = sum(e >= agree_m for e in errors)
    conflict = sum(e <= -agree_m for e in errors)
    visible = [abs(e) for e in errors if e < agree_m]  # all but the occluded ones

    def pct(k: int) -> float | None:
        return round(100 * k / n, 2) if n else None

    return {
        "points_in_view": n,
        "agree_pct": pct(len(agree)),
        "occluded_pct": pct(occluded),
        "conflict_pct": pct(conflict),
        "median_abs_err_m": round(_median([abs(e) for e in agree]), 4) if agree else None,
        "p95_abs_err_visible_m": round(percentile(visible, 95), 4) if visible else None,
        "median_signed_err_m": round(_median(agree), 4) if agree else None,
    }


def floor_points(points: Iterable[Sequence[float]], band_m: float = 0.05) -> dict[str, float]:
    """Height of the returns from the floor (z = 0 in the cell): a check of the lidar's pose."""
    z = [p[2] for p in points if abs(p[2]) < band_m]
    return {
        "points": len(z),
        "median_z_m": round(_median(z), 4) if z else None,
        "p95_abs_z_m": round(percentile([abs(v) for v in z], 95), 4) if z else None,
    }


def write_ply(path: Path, points: Iterable[Sequence[float]]) -> Path:
    """ASCII PLY, readable by CloudCompare, MeshLab and Open3D."""
    pts = [tuple(p) for p in points]
    head = [
        "ply",
        "format ascii 1.0",
        "comment factory-twin E2 RTX lidar scan, world frame, metres",
        f"element vertex {len(pts)}",
        "property float x",
        "property float y",
        "property float z",
        "end_header",
    ]
    body = (f"{x:.4f} {y:.4f} {z:.4f}" for x, y, z in pts)
    path.write_text("\n".join([*head, *body]) + "\n", encoding="utf-8")
    return path


def range_color(r: float, r_max: float = 8.0) -> tuple[int, int, int]:
    """Near = yellow, far = purple (a short viridis-like ramp)."""
    stops = [(253, 231, 37), (53, 183, 121), (49, 104, 142), (68, 1, 84)]
    t = min(max(r / r_max, 0.0), 1.0) * (len(stops) - 1)
    i = min(int(t), len(stops) - 2)
    a, b = stops[i], stops[i + 1]
    f = t - i
    return tuple(round(a[k] + (b[k] - a[k]) * f) for k in range(3))
