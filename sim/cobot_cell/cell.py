"""Cell scene helpers (D1). Pure `pxr`: runs in the repo venv and inside Kit.

The scene is `scenes/cell.usda` with three sublayers (assets, lighting, layout). Assets are
referenced by search path, e.g. `@simready/transformador_trifasico.usd@`, which resolves
against `PXR_AR_DEFAULT_SEARCH_PATH` (USD_ROOT). With `usd-core` the search path goes to
`Ar.DefaultResolver`; inside Kit the Omniverse resolver takes it from
`omni.client.add_default_search_path` (see `open_cell.py`).
"""

from __future__ import annotations

from dataclasses import dataclass

from pxr import Ar, Gf, Usd, UsdGeom

from sim.cobot_cell.paths import REPO, SCENE, search_paths

__all__ = ["REPO", "SCENE", "Zone", "search_paths", "set_usd_core_search_path", "zones"]
ZONE_ATTR = "twin:zoneKind"
ZONES_PATH = "/World/Zones"
COBOT_MOUNT = "/World/CobotMount"


@dataclass(frozen=True)
class Zone:
    """A surface to cover: the top face of a guide box, axis-aligned in world space."""

    name: str
    kind: str  # "floor" | "workstation"
    min_xy: tuple[float, float]
    max_xy: tuple[float, float]
    z: float  # height of the surface

    @property
    def area(self) -> float:
        return (self.max_xy[0] - self.min_xy[0]) * (self.max_xy[1] - self.min_xy[1])

    def contains(self, x: float, y: float) -> bool:
        return self.min_xy[0] <= x <= self.max_xy[0] and self.min_xy[1] <= y <= self.max_xy[1]


def set_usd_core_search_path(paths: list[str]) -> None:
    """Point the usd-core default resolver at `paths` (search-path asset references)."""
    Ar.DefaultResolver.SetDefaultSearchPath([str(p) for p in paths])


def zones(stage: Usd.Stage) -> list[Zone]:
    """Coverage zones under /World/Zones, in authored order."""
    root = stage.GetPrimAtPath(ZONES_PATH)
    if not root:
        return []
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.guide])
    out = []
    for prim in root.GetChildren():
        attr = prim.GetAttribute(ZONE_ATTR)
        if not attr or not attr.HasValue():
            continue
        box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        lo, hi = box.GetMin(), box.GetMax()
        out.append(Zone(prim.GetName(), attr.Get(), (lo[0], lo[1]), (hi[0], hi[1]), hi[2]))
    return out


def unresolved_references(stage: Usd.Stage) -> list[str]:
    """Asset paths of references and payloads authored on composed prims that do not resolve.

    A reference that fails to resolve leaves the prim empty and only logs a warning, so the
    authored specs are checked against the resolver directly.
    """
    missing = set()
    for prim in stage.Traverse():
        for spec in prim.GetPrimStack():
            arcs = list(spec.referenceList.GetAddedOrExplicitItems())
            arcs += list(spec.payloadList.GetAddedOrExplicitItems())
            for arc in arcs:
                if arc.assetPath and not _resolves(stage, spec.layer, arc.assetPath):
                    missing.add(arc.assetPath)
    return sorted(missing)


def _resolves(stage: Usd.Stage, layer, asset_path: str) -> bool:
    resolver = Ar.GetResolver()
    with Ar.ResolverContextBinder(stage.GetPathResolverContext()):
        identifier = resolver.CreateIdentifier(asset_path, Ar.ResolvedPath(layer.resolvedPath))
        return bool(resolver.Resolve(identifier))


def world_range(stage: Usd.Stage, path: str) -> Gf.Range3d:
    purposes = [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), purposes)
    return cache.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
