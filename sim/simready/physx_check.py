"""PhysX check of a fixed SimReady asset: do its colliders and physics materials work?

The asset is referenced into a new stage standing on a floor, and PhysX loads it. Rays
cast straight down over the parts that carry a given label (default: the lid) build a
height map of the asset's colliders and report which collider and physics material is under
each drop point. Steel pucks are then dropped 5 cm above those points. A puck passes when
it settles on the surface the height map holds under its final position, i.e. it neither
fell through the asset nor floats. Sliding on a sloped part is reported, not failed.

    <ISAAC_SIM_ROOT>\\python.bat -m sim.simready.physx_check <asset.usd> [--label lid]

Writes ``<out>/metrics.json`` (default ``<MEDIA_ROOT>/runs/physx_check/<timestamp>``).
"""

from __future__ import annotations

import argparse
import sys
import time
from collections.abc import Sequence
from datetime import datetime
from pathlib import Path

from pipeline.config import get_settings
from sim.runner.kit import app_config
from sim.runner.metrics import resolve_out_dir, summarize_ms, write_metrics

RUN_NAME = "physx_check"
PUCK_RADIUS = 0.04  # m
PUCK_HEIGHT = 0.03  # m; thicker than one step of fall at dt = 1/120 s, so no tunnelling
DROP_HEIGHT = 0.05  # m above the surface
MAP_STEP = 0.01  # m, height-map grid
MAP_MARGIN = 0.4  # m around the labelled parts, room for sliding
FLATNESS = 0.002  # m, height range allowed under a drop spot


class HeightMap:
    """Collider heights on a regular x/y grid; `owners` holds the collider hit by each ray
    (None where a ray hit nothing)."""

    def __init__(
        self,
        x0: float,
        y0: float,
        step: float,
        heights: list[list[float | None]],
        owners: list[list[str | None]] | None = None,
    ):
        self.x0, self.y0, self.step, self.heights = x0, y0, step, heights
        self.owners = owners or [[None] * len(row) for row in heights]

    def _cells(self, x: float, y: float, radius: float):
        ci, cj = round((x - self.x0) / self.step), round((y - self.y0) / self.step)
        r = int(radius / self.step) + 1
        for i in range(max(ci - r, 0), min(ci + r + 1, len(self.heights))):
            for j in range(max(cj - r, 0), min(cj + r + 1, len(self.heights[i]))):
                px, py = self.x0 + i * self.step, self.y0 + j * self.step
                if (px - x) ** 2 + (py - y) ** 2 <= radius**2:
                    yield i, j

    def highest_under(self, x: float, y: float, radius: float) -> float | None:
        """Highest sample within `radius` of (x, y): where a flat disc would rest."""
        zs = [self.heights[i][j] for i, j in self._cells(x, y, radius)]
        zs = [z for z in zs if z is not None]
        return max(zs) if zs else None

    def flat_spots(
        self,
        lo: Sequence[float],
        hi: Sequence[float],
        radius: float,
        owners: Sequence[str] = (),
        flatness: float = FLATNESS,
        count: int = 3,
    ) -> list[tuple[float, float]]:
        """Up to `count` spread-out points in the x/y box lo..hi where every sample within
        `radius` exists, belongs to one of `owners` (path prefixes; any when empty) and
        varies by at most `flatness`. Farthest-point order, starting nearest the box centre."""
        candidates = []
        for i, row in enumerate(self.heights):
            for j in range(len(row)):
                x, y = self.x0 + i * self.step, self.y0 + j * self.step
                if not (lo[0] <= x <= hi[0] and lo[1] <= y <= hi[1]):
                    continue
                cells = list(self._cells(x, y, radius))
                zs = [self.heights[a][b] for a, b in cells]
                if any(z is None for z in zs) or max(zs) - min(zs) > flatness:
                    continue
                if owners and not all(
                    any((self.owners[a][b] or "").startswith(o) for o in owners) for a, b in cells
                ):
                    continue
                candidates.append((x, y))
        if not candidates:
            return []
        cx, cy = (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2
        chosen = [min(candidates, key=lambda p: (p[0] - cx) ** 2 + (p[1] - cy) ** 2)]
        while len(chosen) < min(count, len(candidates)):
            chosen.append(
                max(
                    candidates,
                    key=lambda p: min((p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2 for q in chosen),
                )
            )
        return chosen


def judge(
    start_xy: Sequence[float],
    final: Sequence[float],
    surface_z: float | None,
    moved_last_s: float,
    half_height: float = PUCK_HEIGHT / 2,
    tol_gap: float = 0.01,
    tol_still: float = 0.002,
) -> dict[str, object]:
    """Did a puck settle on the surface under its final position?
    tol_gap allows for a puck tilted on a bolt head or an edge."""
    drift = ((final[0] - start_xy[0]) ** 2 + (final[1] - start_xy[1]) ** 2) ** 0.5
    result: dict[str, object] = {
        "drift_mm": round(drift * 1000, 1),
        "moved_last_s_mm": round(moved_last_s * 1000, 2),
    }
    if surface_z is None:
        return result | {"gap_mm": None, "rests_on_surface": False}
    gap = final[2] - half_height - surface_z
    return result | {
        "gap_mm": round(gap * 1000, 2),
        "rests_on_surface": abs(gap) <= tol_gap and moved_last_s <= tol_still,
    }


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Drop pucks on a SimReady asset in PhysX.")
    p.add_argument("usd", type=Path, help="fixed asset (pipeline.simready.validate --fix)")
    p.add_argument("--label", default="lid", help="drop on parts with this class label")
    p.add_argument("--seconds", type=float, default=4.0, help="simulated time")
    p.add_argument("--dt", type=float, default=1 / 120, help="physics step")
    p.add_argument("--out", help="output dir (default: <MEDIA_ROOT>/runs/physx_check/<ts>)")
    args = p.parse_args(argv)
    if args.seconds <= 0 or args.dt <= 0:
        p.error("--seconds and --dt must be > 0")
    return args


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    if not args.usd.is_file():
        raise FileNotFoundError(args.usd)
    settings = get_settings()
    media_root = None if args.out else settings.require("media_root").media_root
    out_dir = resolve_out_dir(args.out, media_root, RUN_NAME, datetime.now())

    from isaacsim import SimulationApp

    simulation_app = SimulationApp(app_config(settings))

    import isaacsim.core.experimental.utils.stage as stage_utils
    from isaacsim.core.simulation_manager import SimulationManager
    from omni.physx import get_physx_interface, get_physx_scene_query_interface
    from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdSemantics

    stage = stage_utils.create_new_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")

    t0 = time.perf_counter()
    asset = UsdGeom.Xform.Define(stage, "/World/Asset")
    asset.GetPrim().GetReferences().AddReference(str(args.usd.resolve()).replace("\\", "/"))
    simulation_app.update()
    load_s = time.perf_counter() - t0

    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, "render"])
    lo_z = bbox.ComputeWorldBound(asset.GetPrim()).ComputeAlignedRange().GetMin()[2]
    asset.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -lo_z))  # stand on the floor (z = 0)
    bbox.Clear()

    floor = UsdGeom.Cube.Define(stage, "/World/Floor")
    floor.CreateSizeAttr(1.0)
    floor.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.05))
    floor.AddScaleOp().Set(Gf.Vec3f(20.0, 20.0, 0.1))
    UsdPhysics.CollisionAPI.Apply(floor.GetPrim())

    query = UsdSemantics.LabelsQuery("class", Usd.TimeCode.Default())
    targets = [
        p
        for p in Usd.PrimRange(asset.GetPrim(), Usd.TraverseInstanceProxies())
        if args.label in query.ComputeUniqueDirectLabels(p)
    ]
    if not targets:
        raise RuntimeError(f"no prim labelled '{args.label}' in {args.usd}")
    rng = Gf.Range3d()
    for p in targets:
        rng.UnionWith(bbox.ComputeWorldBound(p).ComputeAlignedRange())
    top = bbox.ComputeWorldBound(asset.GetPrim()).ComputeAlignedRange().GetMax()[2]

    SimulationManager.setup_simulation(dt=args.dt)
    t0 = time.perf_counter()
    SimulationManager.initialize_physics()
    physics_load_s = time.perf_counter() - t0

    scene_query = get_physx_scene_query_interface()

    def cast(x: float, y: float) -> dict:
        return scene_query.raycast_closest((x, y, top + 0.1), (0.0, 0.0, -1.0), top + 2.0)

    t0 = time.perf_counter()
    x0, y0 = rng.GetMin()[0] - MAP_MARGIN, rng.GetMin()[1] - MAP_MARGIN
    nx = round((rng.GetSize()[0] + 2 * MAP_MARGIN) / MAP_STEP) + 1
    ny = round((rng.GetSize()[1] + 2 * MAP_MARGIN) / MAP_STEP) + 1
    heights, owners = [], []
    for i in range(nx):
        row, who = [], []
        for j in range(ny):
            hit = cast(x0 + i * MAP_STEP, y0 + j * MAP_STEP)
            row.append(float(hit["position"][2]) if hit.get("hit") else None)
            who.append(hit.get("collision") if hit.get("hit") else None)
        heights.append(row)
        owners.append(who)
    height_map = HeightMap(x0, y0, MAP_STEP, heights, owners)
    map_s = time.perf_counter() - t0
    points = height_map.flat_spots(
        rng.GetMin(), rng.GetMax(), 1.5 * PUCK_RADIUS, owners=[str(p.GetPath()) for p in targets]
    )
    if not points:
        raise RuntimeError(f"no flat spot of {2 * PUCK_RADIUS} m on parts labelled {args.label}")

    below = [cast(x, y) for x, y in points]
    pucks = []
    for i, ((x, y), hit) in enumerate(zip(points, below, strict=True)):
        if not hit.get("hit"):
            raise RuntimeError(f"no collider under drop point {x:.3f}, {y:.3f}")
        z = float(hit["position"][2]) + DROP_HEIGHT + PUCK_HEIGHT / 2
        puck = UsdGeom.Cylinder.Define(stage, f"/World/Puck_{i}")
        puck.CreateRadiusAttr(PUCK_RADIUS)
        puck.CreateHeightAttr(PUCK_HEIGHT)
        puck.CreateAxisAttr(UsdGeom.Tokens.z)
        puck.AddTranslateOp().Set(Gf.Vec3d(x, y, z))
        UsdPhysics.RigidBodyAPI.Apply(puck.GetPrim())
        UsdPhysics.CollisionAPI.Apply(puck.GetPrim())
        UsdPhysics.MassAPI.Apply(puck.GetPrim()).CreateDensityAttr(7850.0)
        pucks.append(str(puck.GetPath()))
    simulation_app.update()

    physx = get_physx_interface()

    def position(path: str) -> list[float]:
        return [float(c) for c in physx.get_rigidbody_transformation(path)["position"]]

    steps = round(args.seconds / args.dt)
    last = max(1, round(0.5 / args.dt))  # the last 0.5 s
    step_s, track = [], {p: [] for p in pucks}
    for _ in range(steps):
        s0 = time.perf_counter()
        SimulationManager.step(steps=1)
        step_s.append(time.perf_counter() - s0)
        for p in pucks:
            track[p].append(position(p))

    drops = []
    for path, (x, y), hit in zip(pucks, points, below, strict=True):
        final = track[path][-1]
        ref = track[path][-last]
        moved = sum((a - b) ** 2 for a, b in zip(final, ref, strict=True)) ** 0.5
        surface = height_map.highest_under(final[0], final[1], PUCK_RADIUS)
        entry = {
            "puck": path,
            "start_xy": [round(x, 4), round(y, 4)],
            "final": [round(c, 4) for c in final],
            "collider_at_start": hit.get("collision"),
            "physics_material_at_start": hit.get("material"),
            "surface_z_at_start": round(float(hit["position"][2]), 4),
            "surface_z_at_rest": None if surface is None else round(surface, 4),
        } | judge((x, y), final, surface, moved)
        drops.append(entry)
        print(f"[physx_check] {entry}", flush=True)

    metrics = {
        "run": RUN_NAME,
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "asset": str(args.usd),
        "label": args.label,
        "labelled_prims": len(targets),
        "asset_load_s": round(load_s, 3),
        "physics_load_s": round(physics_load_s, 3),
        "height_map": {"samples": nx * ny, "step_m": MAP_STEP, "seconds": round(map_s, 2)},
        "dt": args.dt,
        "steps": steps,
        "step": summarize_ms(step_s),
        "drops": drops,
        "passed": all(d["rests_on_surface"] for d in drops),
    }
    out = write_metrics(out_dir, metrics)
    print(f"[physx_check] passed={metrics['passed']} metrics: {out}", flush=True)
    simulation_app.close()  # may terminate the process: everything is written above
    return 0 if metrics["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
