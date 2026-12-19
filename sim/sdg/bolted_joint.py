"""F1: a procedural bolted steel connection with labelled bolt defects. Pure usd-core.

The classes follow the real evaluation set (F0, SDNET 2025): a bolt-and-nut is `fixed`,
`loosened`, `missing` or `corroded`. Each bolt slot of a plate gets one state; the
`plan_joint` part is plain Python and deterministic for a seed, `build_joint` writes the USD.

Geometry is an M20 bolt on a 12 mm plate (metres, Z out of the plate):
- `fixed`: washer and nut seated on the plate, 12 mm of thread past the nut;
- `loosened`: washer and nut backed off the plate by 4-12 mm and turned;
- `missing`: an empty 22 mm hole (the box goes around the hole);
- `corroded`: seated like `fixed`, rust material on the hardware and a rust stain around it.

Every slot is an Xform `Bolt_<i>` with `SemanticsLabelsAPI:class` = its state, so Replicator's
bounding-box and segmentation annotators label it as one object.

    python -m sim.sdg.bolted_joint -o joint.usda --seed 7   # write one joint to look at
"""

from __future__ import annotations

import argparse
import math
import random
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path

CLASSES = ("fixed", "loosened", "missing", "corroded")
# Balanced on purpose: the real set is mostly fixed bolts; the rarer defects get more samples.
DEFAULT_WEIGHTS = {"fixed": 0.4, "loosened": 0.2, "missing": 0.2, "corroded": 0.2}

PLATE = (0.40, 0.30, 0.012)  # x, y, thickness
SPACING = (0.10, 0.09)
HEAD_AF = 0.030  # nut / head across flats
NUT_H = 0.016
WASHER_OD, WASHER_T = 0.037, 0.003
SHANK_D = 0.020
THREAD_PAST_NUT = 0.012
HOLE_D = 0.022
LOOSE_LIFT = (0.004, 0.012)


@dataclass(frozen=True)
class BoltSpec:
    index: int
    x: float
    y: float
    state: str
    lift_m: float = 0.0  # nut and washer off the plate (loosened)
    turn_deg: float = 0.0  # nut rotation about the bolt axis


def plan_joint(
    seed: int,
    rows: int = 2,
    cols: int = 3,
    weights: Mapping[str, float] = DEFAULT_WEIGHTS,
) -> list[BoltSpec]:
    """Bolt grid centred on the plate, one state per bolt; same seed, same joint."""
    rng = random.Random(seed)
    names = list(weights)
    w = [weights[n] for n in names]
    specs = []
    for r in range(rows):
        for c in range(cols):
            i = r * cols + c
            x = (c - (cols - 1) / 2) * SPACING[0]
            y = (r - (rows - 1) / 2) * SPACING[1]
            state = rng.choices(names, w)[0]
            lift = rng.uniform(*LOOSE_LIFT) if state == "loosened" else 0.0
            turn = rng.uniform(0.0, 60.0)
            specs.append(BoltSpec(i, x, y, state, round(lift, 4), round(turn, 2)))
    return specs


def class_counts(specs: Sequence[BoltSpec]) -> dict[str, int]:
    return {c: sum(s.state == c for s in specs) for c in CLASSES}


def hex_prism(across_flats: float, height: float) -> tuple[list, list, list]:
    """Points, face vertex counts and indices of a hexagonal prism on z = 0..height."""
    r = across_flats / math.sqrt(3)  # circumradius
    ring = [
        (r * math.cos(math.radians(60 * k + 30)), r * math.sin(math.radians(60 * k + 30)))
        for k in range(6)
    ]
    points = [(x, y, 0.0) for x, y in ring] + [(x, y, height) for x, y in ring]
    counts, idx = [6, 6], [5, 4, 3, 2, 1, 0, 6, 7, 8, 9, 10, 11]
    for k in range(6):
        n = (k + 1) % 6
        counts.append(4)
        idx += [k, n, n + 6, k + 6]
    return points, counts, idx


# --- USD -----------------------------------------------------------------------------------

MATERIALS = {
    # name: (base colour, metallic, roughness)
    "Steel": ((0.55, 0.56, 0.58), 1.0, 0.35),
    "Paint": ((0.18, 0.30, 0.42), 0.0, 0.55),
    "Zinc": ((0.72, 0.73, 0.75), 1.0, 0.3),
    "Rust": ((0.45, 0.20, 0.08), 0.0, 0.9),
    "RustStain": ((0.38, 0.17, 0.07), 0.0, 0.95),
    "Hole": ((0.02, 0.02, 0.02), 0.0, 0.9),
    # distractors
    "BlackPlastic": ((0.03, 0.03, 0.03), 0.0, 0.45),
    "RedPlastic": ((0.60, 0.05, 0.04), 0.0, 0.4),
    "BluePlastic": ((0.05, 0.15, 0.55), 0.0, 0.4),
    "Cloth": ((0.70, 0.68, 0.62), 0.0, 1.0),
}

# Things that lie around a bolted joint and are not bolts: a detector must not box them.
# kind: (shape, size (x, y, z) in metres, materials to pick from)
DISTRACTORS = {
    "loose_nut": ("hex", (HEAD_AF, HEAD_AF, NUT_H), ("Zinc", "Steel")),
    "loose_washer": ("cyl", (WASHER_OD, WASHER_OD, WASHER_T), ("Zinc", "Steel")),
    "spanner": ("box", (0.18, 0.025, 0.006), ("Steel", "RedPlastic")),
    "marker": ("rod", (0.13, 0.014, 0.014), ("BlackPlastic", "RedPlastic", "BluePlastic")),
    "cable": ("rod", (0.35, 0.008, 0.008), ("BlackPlastic", "BluePlastic")),
    "rag": ("box", (0.14, 0.11, 0.004), ("Cloth",)),
}


@dataclass(frozen=True)
class Distractor:
    kind: str
    x: float
    y: float
    turn_deg: float
    material: str


def define_materials(stage, root: str = "/Looks") -> dict[str, object]:
    from pxr import Sdf, UsdShade

    out = {}
    for name, (color, metallic, rough) in MATERIALS.items():
        mat = UsdShade.Material.Define(stage, f"{root}/{name}")
        sh = UsdShade.Shader.Define(stage, f"{root}/{name}/Preview")
        sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(color)
        sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
        mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        out[name] = mat
    return out


def _bind(prim, mat) -> None:
    from pxr import UsdShade

    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)


def _xform(stage, path: str, translate=(0.0, 0.0, 0.0), rotate_z: float = 0.0):
    from pxr import Gf, UsdGeom

    x = UsdGeom.Xform.Define(stage, path)
    x.AddTranslateOp().Set(Gf.Vec3d(*translate))
    if rotate_z:
        x.AddRotateZOp().Set(rotate_z)
    return x


def _cylinder(stage, path: str, radius: float, height: float, z0: float, mat):
    from pxr import Gf, UsdGeom

    c = UsdGeom.Cylinder.Define(stage, path)
    c.CreateRadiusAttr(radius)
    c.CreateHeightAttr(height)
    c.CreateAxisAttr("Z")
    c.AddTranslateOp().Set(Gf.Vec3d(0, 0, z0 + height / 2))
    _bind(c.GetPrim(), mat)
    return c


def _hex(stage, path: str, af: float, height: float, z0: float, mat):
    from pxr import Gf, UsdGeom

    pts, counts, idx = hex_prism(af, height)
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr([Gf.Vec3f(*p) for p in pts])
    m.CreateFaceVertexCountsAttr(counts)
    m.CreateFaceVertexIndicesAttr(idx)
    m.CreateSubdivisionSchemeAttr("none")
    m.AddTranslateOp().Set(Gf.Vec3d(0, 0, z0))
    _bind(m.GetPrim(), mat)
    return m


def build_joint(
    stage, root: str, specs: Sequence[BoltSpec], mats: Mapping[str, object]
) -> list[str]:
    """Plate and bolts under `root` (plate top face at z = 0). Returns the labelled bolt paths."""
    from pxr import Gf, UsdGeom, UsdSemantics

    _xform(stage, root)
    plate = UsdGeom.Cube.Define(stage, f"{root}/Plate")
    plate.CreateSizeAttr(1.0)
    plate.AddTranslateOp().Set(Gf.Vec3d(0, 0, -PLATE[2] / 2))
    plate.AddScaleOp().Set(Gf.Vec3f(*PLATE))
    _bind(plate.GetPrim(), mats["Paint"])
    # labelled under its own taxonomy, so the "class" boxes are only the bolts
    UsdSemantics.LabelsAPI.Apply(plate.GetPrim(), "part").CreateLabelsAttr(["plate"])
    paths = []
    for s in specs:
        path = f"{root}/Bolt_{s.index}"
        bolt = _xform(stage, path, (s.x, s.y, 0.0), s.turn_deg)
        UsdSemantics.LabelsAPI.Apply(bolt.GetPrim(), "class").CreateLabelsAttr([s.state])
        paths.append(path)
        if s.state == "missing":
            _cylinder(stage, f"{path}/Hole", HOLE_D / 2, 0.0006, 0.0, mats["Hole"])
            continue
        hw = mats["Rust"] if s.state == "corroded" else mats["Zinc"]
        if s.state == "corroded":
            _cylinder(stage, f"{path}/Stain", WASHER_OD * 0.95, 0.0004, 0.0, mats["RustStain"])
        z = s.lift_m
        _cylinder(stage, f"{path}/Washer", WASHER_OD / 2, WASHER_T, z, hw)
        _hex(stage, f"{path}/Nut", HEAD_AF, NUT_H, z + WASHER_T, hw)
        # the bolt itself does not move: more thread shows when the nut backs off
        shank_top = WASHER_T + NUT_H + THREAD_PAST_NUT
        _cylinder(stage, f"{path}/Shank", SHANK_D / 2, shank_top, 0.0, hw)
    return paths


def build_distractors(
    stage, root: str, items: Sequence[Distractor], mats: Mapping[str, object]
) -> list[str]:
    """Loose parts lying on the plate (top face z = 0), labelled `part:distractor`, no class."""
    from pxr import Gf, UsdGeom, UsdSemantics

    _xform(stage, root)
    paths = []
    for k, d in enumerate(items):
        shape, (sx, sy, sz), _ = DISTRACTORS[d.kind]
        path = f"{root}/{d.kind}_{k}"
        _xform(stage, path, (d.x, d.y, 0.0), d.turn_deg)
        mat = mats[d.material]
        if shape == "hex":
            _hex(stage, f"{path}/Geom", sx, sz, 0.0, mat)
        elif shape == "cyl":
            _cylinder(stage, f"{path}/Geom", sx / 2, sz, 0.0, mat)
        elif shape == "rod":
            c = UsdGeom.Cylinder.Define(stage, f"{path}/Geom")
            c.CreateRadiusAttr(sy / 2)
            c.CreateHeightAttr(sx)
            c.CreateAxisAttr("X")
            c.AddTranslateOp().Set(Gf.Vec3d(0, 0, sz / 2))
            _bind(c.GetPrim(), mat)
        else:
            b = UsdGeom.Cube.Define(stage, f"{path}/Geom")
            b.CreateSizeAttr(1.0)
            b.AddTranslateOp().Set(Gf.Vec3d(0, 0, sz / 2))
            b.AddScaleOp().Set(Gf.Vec3f(sx, sy, sz))
            _bind(b.GetPrim(), mat)
        UsdSemantics.LabelsAPI.Apply(stage.GetPrimAtPath(path), "part").CreateLabelsAttr(
            ["distractor"]
        )
        paths.append(path)
    return paths


def write_joint(path: Path, seed: int, rows: int = 2, cols: int = 3) -> Path:
    from pxr import Usd, UsdGeom

    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    mats = define_materials(stage, "/Joint/Looks")
    build_joint(stage, "/Joint/Geom", plan_joint(seed, rows, cols), mats)
    stage.SetDefaultPrim(stage.GetPrimAtPath("/Joint"))
    stage.GetRootLayer().Save()
    return path


def main(argv: Sequence[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("-o", "--out", type=Path, required=True)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--rows", type=int, default=2)
    p.add_argument("--cols", type=int, default=3)
    a = p.parse_args(argv)
    write_joint(a.out, a.seed, a.rows, a.cols)
    print(f"{a.out}: {class_counts(plan_joint(a.seed, a.rows, a.cols))}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
