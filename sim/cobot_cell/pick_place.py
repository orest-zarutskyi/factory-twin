"""The D2 cobot task: pick above the workstation, carry, hover over the transformer lid, return.

Targets are tool positions in world coordinates (metres, Z-up); the arm base sits at
`MOUNT` with yaw 0, so a world point maps to the base frame by subtracting `MOUNT`.
Joint values come from `kinematics.ik_tool_down`. Pure Python.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

from sim.cobot_cell.kinematics import Chain, ik_tool_down
from sim.cobot_cell.trajectory import Trajectory, Waypoint

MOUNT = (0.9, -1.0, 0.9)  # /World/CobotMount, top of the pedestal
BASE_LINK, TIP_LINK = "base_link", "tool0"

# UR10e velocity limits from the URDF (rad/s). UR does not publish acceleration limits
# (config/ur10e/joint_limits.yaml: has_acceleration_limits false); these are assumptions.
VMAX = (2.0944, 2.0944, 3.1416, 3.1416, 3.1416, 3.1416)
AMAX = (8.0, 8.0, 8.0, 12.0, 12.0, 12.0)

# Base angle between the workstation (-2.4 rad) and the transformer (-4.5 rad): short swings.
HOME = (-3.45, -math.pi / 2, math.pi / 2, -math.pi / 2, -math.pi / 2, 0.0)

# name -> (world tool position, hold seconds). Workstation top at z = 0.9,
# transformer top (bushings) at z = 1.775.
TARGETS: tuple[tuple[str, tuple[float, float, float], float], ...] = (
    ("table_above", (0.4, -1.7, 1.15), 0.0),
    ("table_pick", (0.4, -1.7, 1.0), 0.5),
    ("table_above", (0.4, -1.7, 1.15), 0.0),
    ("carry", (0.7, -0.9, 1.75), 0.0),
    ("lid_above", (0.55, -0.35, 1.9), 0.5),
    ("carry", (0.7, -0.9, 1.75), 0.0),
)


def to_base(world: Sequence[float], mount: Sequence[float] = MOUNT) -> tuple[float, float, float]:
    return tuple(w - m for w, m in zip(world, mount, strict=True))


def nearest_turn(
    angle: float, ref: float, lower: float = -2 * math.pi, upper: float = 2 * math.pi
) -> float:
    """The equivalent of `angle` (+- k * 2 pi) closest to `ref` within [lower, upper]."""
    candidates = [angle + k * 2 * math.pi for k in range(-2, 3)]
    candidates = [c for c in candidates if lower <= c <= upper]
    return min(candidates, key=lambda c: abs(c - ref))


def waypoints(chain: Chain, *, home_hold_s: float = 0.5) -> list[Waypoint]:
    """Home -> targets -> home, each target solved with the tool pointing down.

    The base joint turns +-360 deg, so each solution takes the base angle closest to the
    previous waypoint: the arm never swings the long way round.
    """
    out = [Waypoint("home", HOME, home_hold_s)]
    for name, world, hold in TARGETS:
        local = to_base(world)
        seed = (math.atan2(local[1], local[0]), -1.2, 1.6)
        q = list(ik_tool_down(chain, local, seed))
        q[0] = nearest_turn(q[0], out[-1].q[0])
        out.append(Waypoint(name, tuple(q), hold))
    out.append(Waypoint("home", HOME, home_hold_s))
    return out


def plan(chain: Chain, speed: float = 0.5) -> Trajectory:
    return Trajectory.plan(waypoints(chain), VMAX, AMAX, speed=speed)
