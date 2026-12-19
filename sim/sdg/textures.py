"""F1: procedural textures for the bolt scenes: rust and worn paint. Own assets, no licence.

Fractal value noise (a few octaves of bilinearly upsampled random grids), seeded, written as
PNG next to the dataset. Needs numpy and Pillow, so it runs in Isaac Sim's Python; the repo
venv has neither, and the tests skip without them.
"""

from __future__ import annotations

from pathlib import Path

RUST_DARK = (0.20, 0.08, 0.03)
RUST_MID = (0.48, 0.22, 0.08)
RUST_LIGHT = (0.72, 0.42, 0.18)


def fractal_noise(size: int, seed: int, octaves: int = 5, base: int = 4, persistence: float = 0.55):
    """size x size noise in 0..1. Octave k is a (base*2^k)^2 random grid upsampled bilinearly."""
    import numpy as np

    rng = np.random.default_rng(seed)
    out = np.zeros((size, size))
    amp, total = 1.0, 0.0
    for k in range(octaves):
        n = base * 2**k + 1
        grid = rng.random((n, n))
        xs = np.linspace(0, n - 1, size)
        i0 = np.floor(xs).astype(int).clip(0, n - 2)
        f = xs - i0
        rows = grid[i0] * (1 - f)[:, None] + grid[i0 + 1] * f[:, None]
        layer = rows[:, i0] * (1 - f)[None, :] + rows[:, i0 + 1] * f[None, :]
        out += amp * layer
        total += amp
        amp *= persistence
    out /= total
    lo, hi = out.min(), out.max()
    return (out - lo) / (hi - lo + 1e-12)


def _ramp(t, stops):
    import numpy as np

    t = np.clip(t, 0, 1) * (len(stops) - 1)
    i = np.minimum(t.astype(int), len(stops) - 2)
    f = (t - i)[..., None]
    s = np.asarray(stops)
    return s[i] * (1 - f) + s[i + 1] * f


def rust_texture(size: int, seed: int):
    """RGB uint8: mottled rust, dark pits and lighter flaking."""
    import numpy as np

    n = fractal_noise(size, seed)
    pits = fractal_noise(size, seed + 1, octaves=3, base=16) > 0.78
    rgb = _ramp(n, (RUST_DARK, RUST_MID, RUST_LIGHT))
    rgb[pits] *= 0.45
    return (rgb * 255).astype(np.uint8)


def paint_wear_texture(size: int, seed: int, wear: float = 0.03):
    """Greyscale RGB uint8 to multiply with the paint colour: white paint, dark scratches/dirt.

    `wear` is the fraction of the surface that is chipped down to darker primer or metal.
    """
    import numpy as np

    dirt = 0.88 + 0.12 * fractal_noise(size, seed)
    # small chips: high-frequency noise only, so they come out as specks, not blotches
    chips = fractal_noise(size, seed + 7, octaves=3, base=32)
    chipped = chips > np.quantile(chips, 1 - wear)
    grey = np.where(chipped, 0.55, dirt)
    return (np.repeat(grey[..., None], 3, axis=2) * 255).astype(np.uint8)


def write_textures(out: Path, count: int, seed: int, size: int = 512) -> dict[str, list[Path]]:
    """`count` rust and `count` paint-wear PNGs under `out`; same seed, same files."""
    from PIL import Image

    out.mkdir(parents=True, exist_ok=True)
    files: dict[str, list[Path]] = {"rust": [], "paint": []}
    for k in range(count):
        r = out / f"rust_{k:02d}.png"
        Image.fromarray(rust_texture(size, seed * 1000 + 2 * k)).save(r)
        files["rust"].append(r)
        p = out / f"paint_{k:02d}.png"
        Image.fromarray(
            paint_wear_texture(size, seed * 1000 + 2 * k + 1, wear=0.01 + 0.01 * (k % 5))
        ).save(p)
        files["paint"].append(p)
    return files
