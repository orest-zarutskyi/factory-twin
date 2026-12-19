"""Build a simple stand-in for the transformer from primitives (R0.1). Pure usd-core.

    python -m sim.cobot_cell.placeholder     # -> scenes/cell/transformer_placeholder.usda

The CAD transformer (GrabCAD) may be shown publicly only with its author's written permission
(docs/DATA_SOURCES.md). Public renders use this placeholder instead: an oil-immersed
distribution transformer reduced to boxes and cylinders, with the same footprint and height
(1.65 x 0.99 x 1.78 m) so the cobot task and the camera coverage stay comparable. Every part
has a collider, so raycasts (E1) and the cobot's surroundings behave like the real asset.

The asset is centred on x/y with its base at z = 0, metres, Z-up.
"""

from __future__ import annotations

import argparse
import sys
from collections.abc import Sequence
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

from sim.cobot_cell.paths import SCENE

OUT = SCENE.parent / "cell" / "transformer_placeholder.usda"

# name -> (base colour, metallic, roughness)
MATERIALS = {
    "Paint": ((0.42, 0.47, 0.50), 0.4, 0.45),
    "Porcelain": ((0.48, 0.24, 0.12), 0.0, 0.2),
    "Steel": ((0.62, 0.63, 0.65), 0.9, 0.35),
}

TANK = (1.00, 0.70, 1.05)  # x, y, z
SKID_H = 0.08
COVER_H = 0.05
FIN = (0.02, 0.60, 0.85)
FINS_PER_SIDE = 7
HV_X = (-0.30, 0.0, 0.30)
LV_X = (-0.27, -0.09, 0.09, 0.27)


def _material(stage: Usd.Stage, name: str) -> UsdShade.Material:
    color, metallic, roughness = MATERIALS[name]
    mat = UsdShade.Material.Define(stage, f"/Placeholder/Looks/{name}")
    shader = UsdShade.Shader.Define(stage, f"/Placeholder/Looks/{name}/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def _finish(prim: Usd.Prim, material: UsdShade.Material) -> None:
    UsdPhysics.CollisionAPI.Apply(prim)
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)


def box(stage, path, size, center, material) -> Usd.Prim:
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.AddTranslateOp().Set(Gf.Vec3d(*center))
    cube.AddScaleOp().Set(Gf.Vec3f(*size))
    _finish(cube.GetPrim(), material)
    return cube.GetPrim()


def cylinder(stage, path, radius, height, center, material, axis="Z") -> Usd.Prim:
    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateRadiusAttr(radius)
    cyl.CreateHeightAttr(height)
    cyl.CreateAxisAttr(axis)
    cyl.AddTranslateOp().Set(Gf.Vec3d(*center))
    _finish(cyl.GetPrim(), material)
    return cyl.GetPrim()


def bushing(stage, path, x, y, z0, height, radius, sheds, mats) -> None:
    UsdGeom.Xform.Define(stage, path)
    cylinder(stage, f"{path}/Core", radius, height, (x, y, z0 + height / 2), mats["Porcelain"])
    for k in range(sheds):
        z = z0 + 0.06 + k * (height - 0.1) / max(1, sheds - 1)
        cylinder(stage, f"{path}/Shed_{k}", radius * 1.9, 0.015, (x, y, z), mats["Porcelain"])
    cylinder(
        stage, f"{path}/Terminal", radius * 0.45, 0.05, (x, y, z0 + height + 0.025), mats["Steel"]
    )


def build(path: Path = OUT) -> Usd.Stage:
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/Placeholder")
    stage.SetDefaultPrim(root.GetPrim())
    root.GetPrim().SetDocumentation(
        "Primitive stand-in for the CAD transformer, for public renders (R0.1)."
    )
    mats = {name: _material(stage, name) for name in MATERIALS}
    geo = "/Placeholder/Geometry"
    UsdGeom.Scope.Define(stage, geo)

    tx, ty, tz = TANK
    box(stage, f"{geo}/Skid", (tx + 0.3, ty + 0.1, SKID_H), (0, 0, SKID_H / 2), mats["Steel"])
    tank_top = SKID_H + tz
    box(stage, f"{geo}/Tank", TANK, (0, 0, SKID_H + tz / 2), mats["Paint"])
    box(
        stage,
        f"{geo}/Cover",
        (tx + 0.1, ty + 0.1, COVER_H),
        (0, 0, tank_top + COVER_H / 2),
        mats["Paint"],
    )
    lid = tank_top + COVER_H

    # radiator fins on both long sides: x from the tank wall out to +-0.8226 (CAD footprint)
    fx, fy, fz = FIN
    outer = 0.8226 - fx / 2
    for side in (-1, 1):
        for k in range(FINS_PER_SIDE):
            x = side * (tx / 2 + fx / 2 + k * (outer - tx / 2 - fx / 2) / (FINS_PER_SIDE - 1))
            box(
                stage,
                f"{geo}/Fin_{'L' if side < 0 else 'R'}{k}",
                FIN,
                (x, 0, SKID_H + 0.12 + fz / 2),
                mats["Paint"],
            )
        box(
            stage,
            f"{geo}/Header_{'L' if side < 0 else 'R'}",
            (outer - tx / 2, 0.08, 0.06),
            (side * (tx / 2 + (outer - tx / 2) / 2), 0, SKID_H + 0.12 + fz),
            mats["Paint"],
        )

    for i, x in enumerate(HV_X):
        bushing(stage, f"{geo}/HV_{i}", x, -0.15, lid, 0.48, 0.045, 5, mats)
    for i, x in enumerate(LV_X):
        bushing(stage, f"{geo}/LV_{i}", x, 0.2, lid, 0.22, 0.03, 3, mats)

    # conservator on two brackets behind the bushings: top at the CAD height (1.775 m)
    radius, length = 0.12, 0.75
    cz = 1.775 - radius
    cylinder(stage, f"{geo}/Conservator", radius, length, (0, 0.36, cz), mats["Paint"], axis="X")
    for i, x in enumerate((-0.25, 0.25)):
        box(
            stage,
            f"{geo}/Bracket_{i}",
            (0.04, 0.04, cz - lid),
            (x, 0.36, lid + (cz - lid) / 2),
            mats["Steel"],
        )

    stage.GetRootLayer().Save()
    return stage


def main(argv: Sequence[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("-o", "--out", type=Path, default=OUT)
    a = p.parse_args(argv)
    stage = build(a.out)
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_]).ComputeWorldBound(
        stage.GetDefaultPrim()
    )
    r = bbox.ComputeAlignedRange()
    print(
        f"{a.out}: bbox min {[round(v, 3) for v in r.GetMin()]}, "
        f"max {[round(v, 3) for v in r.GetMax()]}"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
