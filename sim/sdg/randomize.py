"""F1: domain randomization of one synthetic frame. Pure and seeded: frame i of seed s is
always the same joint, camera, light and paint.

Ranges follow the real set (F0, SDNET 2025): phone photos of bolted steel taken 0.3-2 m away,
indoors and outdoors. The plate here is 0.4 m wide, so the camera stays closer, to keep
bolts in a similar pixel size range: 0.25-0.8 m.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

from sim.sdg.bolted_joint import DISTRACTORS, PLATE, BoltSpec, Distractor, plan_joint

PAINTS = (
    (0.18, 0.30, 0.42),  # blue-grey primer
    (0.45, 0.45, 0.43),  # grey
    (0.55, 0.12, 0.08),  # oxide red primer
    (0.20, 0.32, 0.20),  # green
    (0.80, 0.62, 0.15),  # safety yellow
    (0.55, 0.56, 0.58),  # bare steel
)


BACKDROPS = ("Steel", "Cloth", "BlackPlastic")
TEXTURE_POOL = 8  # procedural rust / paint-wear textures per dataset (textures.py)


@dataclass(frozen=True)
class FrameParams:
    seed: int
    bolts: tuple[BoltSpec, ...]
    rows: int
    cols: int
    paint: tuple[float, float, float]
    eye: tuple[float, float, float]
    target: tuple[float, float, float]
    roll_deg: float
    dome_intensity: float
    sun_intensity: float
    sun_elevation_deg: float
    sun_azimuth_deg: float
    color_temperature_k: float
    distractors: tuple[Distractor, ...] = ()
    rust_texture: int = 0
    paint_texture: int = 0
    paint_roughness: float = 0.5
    backdrop: str = "Steel"


def frame_seed(seed: int, index: int) -> int:
    return seed * 1_000_003 + index


def sample_frame(seed: int, index: int) -> FrameParams:
    s = frame_seed(seed, index)
    rng = random.Random(s)
    rows, cols = rng.choice(((1, 2), (2, 2), (2, 3), (3, 2), (1, 3)))
    bolts = tuple(plan_joint(s, rows, cols))
    distance = rng.uniform(0.25, 0.8)
    azimuth = math.radians(rng.uniform(0, 360))
    # angle between the view ray and the plate: 35 deg (grazing) to 90 deg (square on)
    elevation = math.radians(rng.uniform(35, 90))
    target = (
        rng.uniform(-0.25, 0.25) * PLATE[0] / 2,
        rng.uniform(-0.25, 0.25) * PLATE[1] / 2,
        0.0,
    )
    eye = (
        target[0] + distance * math.cos(elevation) * math.cos(azimuth),
        target[1] + distance * math.cos(elevation) * math.sin(azimuth),
        target[2] + distance * math.sin(elevation),
    )
    return FrameParams(
        seed=s,
        bolts=bolts,
        rows=rows,
        cols=cols,
        paint=rng.choice(PAINTS),
        eye=tuple(round(v, 4) for v in eye),
        target=tuple(round(v, 4) for v in target),
        roll_deg=round(rng.uniform(-12, 12), 2),
        dome_intensity=round(rng.uniform(150, 600), 1),
        sun_intensity=round(rng.uniform(0, 900), 1),
        sun_elevation_deg=round(rng.uniform(15, 80), 1),
        sun_azimuth_deg=round(rng.uniform(0, 360), 1),
        color_temperature_k=round(rng.uniform(3000, 6500)),
        distractors=sample_distractors(rng),
        rust_texture=rng.randrange(TEXTURE_POOL),
        paint_texture=rng.randrange(TEXTURE_POOL),
        paint_roughness=round(rng.uniform(0.3, 0.8), 3),
        backdrop=rng.choice(BACKDROPS),
    )


def sample_distractors(rng: random.Random, max_items: int = 4) -> tuple[Distractor, ...]:
    """0-4 loose parts anywhere on the plate; they may cover bolts (tight boxes handle that)."""
    out = []
    for _ in range(rng.randint(0, max_items)):
        kind = rng.choice(sorted(DISTRACTORS))
        out.append(
            Distractor(
                kind,
                round(rng.uniform(-0.45, 0.45) * PLATE[0], 4),
                round(rng.uniform(-0.45, 0.45) * PLATE[1], 4),
                round(rng.uniform(0, 360), 1),
                rng.choice(DISTRACTORS[kind][2]),
            )
        )
    return tuple(out)
