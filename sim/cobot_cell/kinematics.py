"""Forward and inverse kinematics from a URDF chain (D2). Pure Python, no numpy.

`Chain.from_urdf(text, base, tip)` collects the joints from `base` to `tip`; `fk(q)` returns the
4x4 pose of `tip` in the `base` frame. `ik_tool_down` places the tool at a point with the tool
axis pointing straight down (the usual pick-and-place pose of a UR arm): the base joint is solved
in closed form, shoulder and elbow by Newton iterations, and the wrist keeps the tool vertical.
Used to pick joint-space waypoints, and to check the imported USD against the URDF in Isaac Sim.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from collections.abc import Sequence
from dataclasses import dataclass

Matrix = list[list[float]]


def identity() -> Matrix:
    return [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]


def matmul(a: Matrix, b: Matrix) -> Matrix:
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def rpy_matrix(xyz: Sequence[float], rpy: Sequence[float]) -> Matrix:
    """URDF origin: translation `xyz`, rotation Rz(yaw) Ry(pitch) Rx(roll)."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = (
        math.cos(r),
        math.sin(r),
        math.cos(p),
        math.sin(p),
        math.cos(y),
        math.sin(y),
    )
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0]],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1]],
        [-sp, cp * sr, cp * cr, xyz[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def axis_rotation(axis: Sequence[float], angle: float) -> Matrix:
    """Rotation by `angle` about a unit `axis` (Rodrigues)."""
    x, y, z = axis
    c, s, t = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0.0],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0.0],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


@dataclass(frozen=True)
class Joint:
    name: str
    type: str
    origin: Matrix
    axis: tuple[float, float, float]
    lower: float | None = None
    upper: float | None = None


def _floats(text: str | None, default: str) -> list[float]:
    return [float(v) for v in (text or default).split()]


@dataclass(frozen=True)
class Chain:
    joints: tuple[Joint, ...]

    @classmethod
    def from_urdf(cls, urdf_text: str, base: str, tip: str) -> Chain:
        root = ET.fromstring(urdf_text)
        by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
        path = []
        link = tip
        while link != base:
            if link not in by_child:
                raise ValueError(f"no joint chain from {base!r} to {tip!r}")
            j = by_child[link]
            path.append(j)
            link = j.find("parent").get("link")
        joints = []
        for j in reversed(path):
            o, a, lim = j.find("origin"), j.find("axis"), j.find("limit")
            origin = rpy_matrix(
                _floats(o.get("xyz") if o is not None else None, "0 0 0"),
                _floats(o.get("rpy") if o is not None else None, "0 0 0"),
            )
            joints.append(
                Joint(
                    j.get("name"),
                    j.get("type"),
                    origin,
                    tuple(_floats(a.get("xyz") if a is not None else None, "1 0 0")),
                    float(lim.get("lower")) if lim is not None and lim.get("lower") else None,
                    float(lim.get("upper")) if lim is not None and lim.get("upper") else None,
                )
            )
        return cls(tuple(joints))

    @property
    def actuated(self) -> list[Joint]:
        return [j for j in self.joints if j.type in ("revolute", "continuous")]

    def fk(self, q: Sequence[float]) -> Matrix:
        actuated = self.actuated
        if len(q) != len(actuated):
            raise ValueError(f"expected {len(actuated)} joint values, got {len(q)}")
        values = dict(zip((j.name for j in actuated), q, strict=True))
        pose = identity()
        for j in self.joints:
            pose = matmul(pose, j.origin)
            if j.name in values:
                pose = matmul(pose, axis_rotation(j.axis, values[j.name]))
        return pose

    def position(self, q: Sequence[float]) -> tuple[float, float, float]:
        m = self.fk(q)
        return (m[0][3], m[1][3], m[2][3])


def tool_down_wrist(q2: float, q3: float) -> tuple[float, float, float]:
    """Wrist angles that keep a UR tool pointing down for given shoulder-lift and elbow angles."""
    return (-math.pi / 2 - q2 - q3, -math.pi / 2, 0.0)


def _solve3(a: list[list[float]], b: list[float]) -> list[float]:
    """3x3 linear solve by Cramer's rule."""

    def det(m: list[list[float]]) -> float:
        return (
            m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
        )

    d = det(a)
    if abs(d) < 1e-12:
        raise ZeroDivisionError("singular Jacobian")
    out = []
    for col in range(3):
        m = [row[:] for row in a]
        for r in range(3):
            m[r][col] = b[r]
        out.append(det(m) / d)
    return out


def ik_tool_down(
    chain: Chain,
    target: Sequence[float],
    seed: Sequence[float] = (0.0, -1.2, 1.6),
    *,
    tol: float = 1e-5,
    max_iter: int = 100,
) -> list[float]:
    """Joint values that put the chain tip at `target` (base frame) with the tool pointing down.

    Newton iterations on (q1, q2, q3) with a numerical Jacobian; the wrist follows
    `tool_down_wrist`. Raises ValueError when the target is not reached (out of reach).
    """
    q = list(seed)

    def full(v: Sequence[float]) -> list[float]:
        return [v[0], v[1], v[2], *tool_down_wrist(v[1], v[2])]

    for _ in range(max_iter):
        p = chain.position(full(q))
        err = [t - c for t, c in zip(target, p, strict=True)]
        if math.sqrt(sum(e * e for e in err)) < tol:
            return full(q)
        h = 1e-6
        jac = [[0.0] * 3 for _ in range(3)]
        for k in range(3):
            dq = q[:]
            dq[k] += h
            pk = chain.position(full(dq))
            for r in range(3):
                jac[r][k] = (pk[r] - p[r]) / h
        step = _solve3(jac, err)
        scale = min(1.0, 0.3 / max(abs(s) for s in step))  # limit the step to 0.3 rad
        q = [qi + scale * si for qi, si in zip(q, step, strict=True)]
    raise ValueError(f"IK did not converge for target {list(target)}")
