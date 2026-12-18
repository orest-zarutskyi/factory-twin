"""Camera coverage of the cell zones (E1). Pure Python: no Kit, no numpy.

The floor plan is sampled on a grid. For each grid point the first surface seen from above
(floor, table top, transformer, robot) is the sample point, found by a downward raycast in
Isaac Sim. A camera *sees* a sample when the point is inside its field of view and range and
the ray from the camera to the point is not blocked (second raycast). A sample is *covered
at resolution* when a camera sees it with at least `min_px_per_m` pixels per metre.

Pixel density at a point, distance r from the camera, at incidence angle theta between the
surface normal and the viewing ray:

    px_per_m = f_px * cos(theta) / r,     f_px = (width / 2) / tan(hfov / 2)

This is the worst direction (along the foreshortened axis), so it is conservative.
"""

from __future__ import annotations

import math
import struct
import tomllib
import zlib
from collections.abc import Callable, Iterable, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path

Vec3 = tuple[float, float, float]


def sub(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def dot(a: Sequence[float], b: Sequence[float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def norm(a: Sequence[float]) -> float:
    return math.sqrt(dot(a, a))


def unit(a: Sequence[float]) -> Vec3:
    n = norm(a)
    if n == 0:
        raise ValueError("zero-length vector")
    return (a[0] / n, a[1] / n, a[2] / n)


@dataclass(frozen=True)
class Camera:
    name: str
    position: Vec3
    target: Vec3
    width: int = 1920
    height: int = 1080
    hfov_deg: float = 90.0
    range_m: float = 12.0

    @property
    def vfov_deg(self) -> float:
        h = math.tan(math.radians(self.hfov_deg) / 2) * self.height / self.width
        return math.degrees(2 * math.atan(h))

    @property
    def f_px(self) -> float:
        return (self.width / 2) / math.tan(math.radians(self.hfov_deg) / 2)

    def basis(self) -> tuple[Vec3, Vec3, Vec3]:
        """forward, right, up (unit). Z-up world; the image is never rolled."""
        forward = unit(sub(self.target, self.position))
        world_up = (0.0, 0.0, 1.0) if abs(forward[2]) < 0.999 else (0.0, 1.0, 0.0)
        right = unit(cross(forward, world_up))
        return forward, right, cross(right, forward)

    def pixel(self, point: Sequence[float]) -> tuple[float, float] | None:
        """Image coordinates (px, origin top-left) of `point`, None when behind the camera."""
        forward, right, up = self.basis()
        d = sub(point, self.position)
        z = dot(d, forward)
        if z <= 1e-9:
            return None
        u = self.width / 2 + self.f_px * dot(d, right) / z
        v = self.height / 2 - self.f_px * dot(d, up) / z
        return u, v

    def in_view(self, point: Sequence[float]) -> bool:
        if norm(sub(point, self.position)) > self.range_m:
            return False
        uv = self.pixel(point)
        return uv is not None and 0 <= uv[0] <= self.width and 0 <= uv[1] <= self.height

    def px_per_m(self, point: Sequence[float], normal: Sequence[float]) -> float:
        to_cam = sub(self.position, point)
        r = norm(to_cam)
        cos_inc = max(0.0, dot(unit(to_cam), unit(normal)))
        return self.f_px * cos_inc / r


@dataclass(frozen=True)
class CameraSet:
    name: str
    cameras: tuple[Camera, ...]
    note: str = ""


@dataclass(frozen=True)
class Config:
    sets: tuple[CameraSet, ...]
    step_m: float = 0.05
    min_px_per_m: float = 150.0
    floor: tuple[float, float, float, float] = (-4.0, 4.0, -3.0, 3.0)  # x0, x1, y0, y1

    def camera_set(self, name: str) -> CameraSet:
        for s in self.sets:
            if s.name == name:
                return s
        raise KeyError(f"no camera set {name!r}; have {[s.name for s in self.sets]}")


def load_config(path: Path) -> Config:
    data = tomllib.loads(Path(path).read_text(encoding="utf-8"))
    defaults = data.get("camera_defaults", {})
    sets = []
    for s in data["sets"]:
        cams = []
        for c in s["cameras"]:
            spec = defaults | c
            cams.append(
                Camera(
                    name=spec["name"],
                    position=tuple(float(v) for v in spec["position"]),
                    target=tuple(float(v) for v in spec["target"]),
                    width=int(spec.get("width", 1920)),
                    height=int(spec.get("height", 1080)),
                    hfov_deg=float(spec.get("hfov_deg", 90.0)),
                    range_m=float(spec.get("range_m", 12.0)),
                )
            )
        names = [c.name for c in cams]
        if len(set(names)) != len(names):
            raise ValueError(f"duplicate camera names in set {s['name']!r}")
        sets.append(CameraSet(s["name"], tuple(cams), s.get("note", "")))
    grid = data.get("grid", {})
    return Config(
        tuple(sets),
        step_m=float(grid.get("step_m", 0.05)),
        min_px_per_m=float(grid.get("min_px_per_m", 150.0)),
        floor=tuple(float(v) for v in grid.get("floor", (-4.0, 4.0, -3.0, 3.0))),
    )


def grid(
    x0: float, x1: float, y0: float, y1: float, step: float
) -> list[tuple[int, int, float, float]]:
    """Cell centres (i, j, x, y), i along x, j along y."""
    nx, ny = round((x1 - x0) / step), round((y1 - y0) / step)
    return [
        (i, j, x0 + (i + 0.5) * step, y0 + (j + 0.5) * step) for j in range(ny) for i in range(nx)
    ]


@dataclass
class Sample:
    i: int
    j: int
    point: Vec3
    normal: Vec3
    zones: tuple[str, ...] = ()
    seen_by: dict[str, float] = field(default_factory=dict)  # camera -> px/m

    def count(self, min_px_per_m: float = 0.0) -> int:
        return sum(1 for d in self.seen_by.values() if d >= min_px_per_m)


# (camera position, point) -> True when nothing blocks the line of sight
LineOfSight = Callable[[Vec3, Vec3], bool]


def evaluate(samples: Iterable[Sample], cameras: Sequence[Camera], clear: LineOfSight) -> None:
    """Fill `seen_by` for each sample."""
    for s in samples:
        s.seen_by = {}
        for cam in cameras:
            if cam.in_view(s.point) and clear(cam.position, s.point):
                s.seen_by[cam.name] = cam.px_per_m(s.point, s.normal)


def zone_stats(
    samples: Sequence[Sample],
    zone_names: Sequence[str],
    cameras: Sequence[Camera],
    min_px_per_m: float,
) -> dict[str, dict[str, object]]:
    out = {}
    for zone in zone_names:
        zs = [s for s in samples if zone in s.zones]
        if not zs:
            out[zone] = {"samples": 0}
            continue
        n = len(zs)

        def pct(k: int, n: int = n) -> float:
            return round(100.0 * k / n, 2)

        best = [max(s.seen_by.values(), default=0.0) for s in zs]
        out[zone] = {
            "samples": n,
            "covered_pct": pct(sum(1 for s in zs if s.count() >= 1)),
            "covered_at_res_pct": pct(sum(1 for s in zs if s.count(min_px_per_m) >= 1)),
            "redundant_pct": pct(sum(1 for s in zs if s.count() >= 2)),
            "best_px_per_m_p50": round(sorted(best)[n // 2], 1),
            "per_camera_pct": {
                c.name: pct(sum(1 for s in zs if c.name in s.seen_by)) for c in cameras
            },
        }
    return out


# --- heatmap ----------------------------------------------------------------------------

# cameras seeing the point at resolution: 0, 1, 2, 3+
COLORS = ((178, 34, 34), (240, 190, 40), (110, 190, 90), (30, 120, 70))
SEEN_LOW_RES = (205, 120, 60)  # seen, but below the required resolution
OUTSIDE = (60, 60, 64)  # not in any zone
OUTLINE = (255, 255, 255)
CAMERA_MARK = (40, 120, 230)


def heatmap_rgb(
    samples: Sequence[Sample],
    nx: int,
    ny: int,
    min_px_per_m: float,
    *,
    zone_rects: Mapping[str, tuple[float, float, float, float]] = {},
    cameras: Sequence[Camera] = (),
    origin: tuple[float, float] = (0.0, 0.0),
    step: float = 1.0,
    scale: int = 4,
) -> list[list[tuple[int, int, int]]]:
    """Top-down image, +y up. Each grid cell becomes `scale` x `scale` pixels."""
    cell = [[OUTSIDE] * nx for _ in range(ny)]
    for s in samples:
        if not s.zones:
            continue
        k = s.count(min_px_per_m)
        if k == 0 and s.count() > 0:
            cell[s.j][s.i] = SEEN_LOW_RES
        else:
            cell[s.j][s.i] = COLORS[min(k, 3)]
    w, h = nx * scale, ny * scale
    img = [[cell[(h - 1 - y) // scale][x // scale] for x in range(w)] for y in range(h)]

    def to_px(x: float, y: float) -> tuple[int, int]:
        return round((x - origin[0]) / step * scale), round(h - (y - origin[1]) / step * scale)

    for x0, x1, y0, y1 in zone_rects.values():
        (px0, py1), (px1, py0) = to_px(x0, y0), to_px(x1, y1)
        for x in range(max(0, px0), min(w, px1 + 1)):
            for y in (py0, py1):
                if 0 <= y < h:
                    img[y][x] = OUTLINE
        for y in range(max(0, py0), min(h, py1 + 1)):
            for x in (px0, px1):
                if 0 <= x < w:
                    img[y][x] = OUTLINE
    for cam in cameras:
        cx, cy = to_px(cam.position[0], cam.position[1])
        for y in range(cy - 4, cy + 5):
            for x in range(cx - 4, cx + 5):
                if 0 <= x < w and 0 <= y < h and (x - cx) ** 2 + (y - cy) ** 2 <= 16:
                    img[y][x] = CAMERA_MARK
    return img


def write_png(path: Path, rows: Sequence[Sequence[tuple[int, int, int]]]) -> Path:
    """Minimal RGB8 PNG writer (zlib + struct), so the venv needs no imaging library."""
    h, w = len(rows), len(rows[0])
    raw = b"".join(b"\x00" + bytes(c for px in row for c in px) for row in rows)

    def chunk(tag: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data))

    png = (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(raw, 9))
        + chunk(b"IEND", b"")
    )
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(png)
    return path
