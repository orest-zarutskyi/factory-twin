"""Joint-space trajectories and tracking statistics (D2). Pure Python.

A trajectory goes through waypoints with quintic (minimum-jerk) segments: zero velocity and
acceleration at every waypoint. Each segment lasts long enough for every joint to stay within
`speed` x its velocity limit and within its acceleration limit:

    peak velocity     = 15/8 * |dq| / T
    peak acceleration = 10 / sqrt(3) * |dq| / T^2
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

PEAK_VEL = 15 / 8
PEAK_ACC = 10 / math.sqrt(3)


@dataclass(frozen=True)
class Waypoint:
    name: str
    q: tuple[float, ...]
    hold_s: float = 0.0


@dataclass(frozen=True)
class Segment:
    start: tuple[float, ...]
    end: tuple[float, ...]
    t0: float
    duration: float  # motion time
    hold_s: float  # time at `end` after the motion
    name: str


def segment_duration(
    q0: Sequence[float], q1: Sequence[float], vmax: Sequence[float], amax: Sequence[float]
) -> float:
    t = 0.0
    for a, b, v, acc in zip(q0, q1, vmax, amax, strict=True):
        d = abs(b - a)
        t = max(t, PEAK_VEL * d / v, math.sqrt(PEAK_ACC * d / acc))
    return t


@dataclass(frozen=True)
class Trajectory:
    segments: tuple[Segment, ...]

    @classmethod
    def plan(
        cls,
        waypoints: Sequence[Waypoint],
        vmax: Sequence[float],
        amax: Sequence[float],
        *,
        speed: float = 1.0,
        min_segment_s: float = 0.5,
    ) -> Trajectory:
        if len(waypoints) < 2:
            raise ValueError("need at least two waypoints")
        if not 0 < speed <= 1:
            raise ValueError("speed is a fraction of the limits, in (0, 1]")
        v = [x * speed for x in vmax]
        a = [x * speed * speed for x in amax]
        t, segs = waypoints[0].hold_s, []
        for w0, w1 in zip(waypoints, waypoints[1:], strict=False):
            dur = max(min_segment_s, segment_duration(w0.q, w1.q, v, a))
            segs.append(Segment(tuple(w0.q), tuple(w1.q), t, dur, w1.hold_s, w1.name))
            t += dur + w1.hold_s
        return cls(tuple(segs))

    @property
    def start(self) -> tuple[float, ...]:
        return self.segments[0].start

    @property
    def duration(self) -> float:
        last = self.segments[-1]
        return last.t0 + last.duration + last.hold_s

    def sample(self, t: float) -> tuple[list[float], list[float]]:
        """Position and velocity at time `t` (clamped to the trajectory)."""
        if t <= self.segments[0].t0:
            return list(self.start), [0.0] * len(self.start)
        for seg in self.segments:
            if t <= seg.t0 + seg.duration:
                s = (t - seg.t0) / seg.duration
                blend = 10 * s**3 - 15 * s**4 + 6 * s**5
                dblend = (30 * s**2 - 60 * s**3 + 30 * s**4) / seg.duration
                q = [a + (b - a) * blend for a, b in zip(seg.start, seg.end, strict=True)]
                qd = [(b - a) * dblend for a, b in zip(seg.start, seg.end, strict=True)]
                return q, qd
            if t <= seg.t0 + seg.duration + seg.hold_s:
                return list(seg.end), [0.0] * len(seg.end)
        return list(self.segments[-1].end), [0.0] * len(self.start)


def tracking_stats(
    names: Sequence[str], commanded: Sequence[Sequence[float]], measured: Sequence[Sequence[float]]
) -> dict[str, dict[str, float]]:
    """Per joint: RMS and max absolute error (rad and deg)."""
    if len(commanded) != len(measured) or not commanded:
        raise ValueError("commanded and measured need the same non-zero length")
    out = {}
    for k, name in enumerate(names):
        errs = [m[k] - c[k] for c, m in zip(commanded, measured, strict=True)]
        rms = math.sqrt(sum(e * e for e in errs) / len(errs))
        peak = max(abs(e) for e in errs)
        out[name] = {
            "rms_rad": rms,
            "max_rad": peak,
            "rms_deg": math.degrees(rms),
            "max_deg": math.degrees(peak),
        }
    return out
