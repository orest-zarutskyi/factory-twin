"""Title cards and caption overlays for the v0.1 video (R0.1).

Needs Pillow: runs inside Isaac Sim's Python (`python.bat`), which ships it. The repo venv
does not, so the import is lazy.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from pathlib import Path

from sim.camera_coverage.coverage import COLORS, OUTSIDE, SEEN_LOW_RES
from sim.release.video import REPO_URL, SIZE

BG = (22, 24, 29)
FG = (235, 237, 240)
DIM = (150, 156, 165)
ACCENT = (118, 185, 0)
FONTS = {
    "regular": ["C:/Windows/Fonts/segoeui.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"],
    "bold": [
        "C:/Windows/Fonts/segoeuib.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
    ],
    "mono": ["C:/Windows/Fonts/consola.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf"],
}


def font(kind: str, size: int):
    from PIL import ImageFont

    for path in FONTS[kind]:
        if Path(path).is_file():
            return ImageFont.truetype(path, size)
    return ImageFont.load_default(size)


def _canvas():
    from PIL import Image, ImageDraw

    img = Image.new("RGB", SIZE, BG)
    return img, ImageDraw.Draw(img)


def _footer(draw, text: str = "factory-twin · v0.1") -> None:
    draw.text((80, SIZE[1] - 70), text, font=font("regular", 26), fill=DIM)


def title_card(path: Path, model: str) -> Path:
    img, d = _canvas()
    d.rectangle((80, 380, 92, 640), fill=ACCENT)
    d.text((130, 370), "factory-twin", font=font("bold", 110), fill=FG)
    d.text(
        (134, 510), "Digital twin of a transformer assembly cell", font=font("regular", 46), fill=FG
    )
    d.text(
        (134, 580),
        "NVIDIA Isaac Sim 6.2 · OpenUSD · PhysX · Python",
        font=font("regular", 34),
        fill=DIM,
    )
    if model == "placeholder":
        note = "Transformer shown as placeholder geometry"
        d.text((134, 660), note, font=font("regular", 28), fill=DIM)
    _footer(d, "v0.1 · cell scene · cobot from URDF · camera coverage · headless runner")
    img.save(path)
    return path


def caption_overlay(path: Path, text: str) -> Path:
    """Transparent 1920x1080 PNG with a caption bar at the bottom."""
    from PIL import Image, ImageDraw

    img = Image.new("RGBA", SIZE, (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    w, h = SIZE
    d.rectangle((0, h - 120, w, h), fill=(10, 12, 16, 190))
    d.rectangle((0, h - 120, 10, h), fill=(*ACCENT, 255))
    d.text((50, h - 92), text, font=font("regular", 38), fill=(*FG, 255))
    d.text(
        (w - 330, 30), "factory-twin · v0.1", font=font("regular", 28), fill=(255, 255, 255, 200)
    )
    img.save(path)
    return path


def coverage_card(path: Path, sets: Mapping[str, Mapping], min_px_per_m: float) -> Path:
    """Heatmaps of two camera sets side by side, per-zone numbers underneath."""
    from PIL import Image

    img, d = _canvas()
    d.text((80, 50), "E1 · Camera coverage of the cell zones", font=font("bold", 52), fill=FG)
    d.text(
        (80, 125),
        f"PhysX raycasts on a 5 cm grid · at res = at least {min_px_per_m:g} px/m (1 cm per pixel)",
        font=font("regular", 30),
        fill=DIM,
    )
    names = list(sets)[:2]
    for k, name in enumerate(names):
        x0 = 80 + k * 900
        heat = Image.open(sets[name]["heatmap"]).convert("RGB").resize((760, 570))
        img.paste(heat, (x0, 200))
        d.text(
            (x0, 785),
            f"{name}: {len(sets[name]['cameras'])} cameras",
            font=font("bold", 32),
            fill=FG,
        )
        y = 835
        for zone, s in sets[name]["zones"].items():
            seen, at_res = s["covered_pct"], s["covered_at_res_pct"]
            line = f"{zone:<12} seen {seen:5.1f} %   at res {at_res:5.1f} %"
            d.text((x0, y), line, font=font("mono", 28), fill=FG)
            y += 40
    legend = [
        (COLORS[0], "unseen"),
        (SEEN_LOW_RES, "seen, low res"),
        (COLORS[1], "1 camera"),
        (COLORS[2], "2"),
        (COLORS[3], "3+"),
        (OUTSIDE, "outside zones"),
    ]
    x = 80
    for color, label in legend:
        d.rectangle((x, 1000, x + 26, 1026), fill=color)
        d.text((x + 36, 996), label, font=font("regular", 26), fill=DIM)
        x += 60 + int(d.textlength(label, font=font("regular", 26)))
    img.save(path)
    return path


def runner_card(path: Path, lines: Sequence[str]) -> Path:
    img, d = _canvas()
    d.text((80, 60), "J1 · Headless runner and regression", font=font("bold", 52), fill=FG)
    d.text(
        (80, 140),
        "One entry point, a validated JSON metrics envelope, checks against committed baselines",
        font=font("regular", 30),
        fill=DIM,
    )
    d.rectangle((80, 230, SIZE[0] - 80, 290 + 42 * len(lines)), fill=(12, 13, 16))
    y = 260
    for line in lines:
        color = (235, 90, 80) if " FAIL " in line else ACCENT if line.startswith(">") else FG
        d.text((110, y), line, font=font("mono", 27), fill=color)
        y += 42
    _footer(d)
    img.save(path)
    return path


def end_card(path: Path, credit_lines: Sequence[str]) -> Path:
    img, d = _canvas()
    d.text((80, 330), "factory-twin", font=font("bold", 90), fill=FG)
    d.text((84, 450), REPO_URL, font=font("regular", 44), fill=ACCENT)
    y = 600
    for line in credit_lines:
        d.text((84, y), line, font=font("regular", 30), fill=DIM)
        y += 48
    d.text(
        (84, y + 20),
        "Built with NVIDIA Isaac Sim 6.2 and OpenUSD.",
        font=font("regular", 30),
        fill=DIM,
    )
    img.save(path)
    return path
