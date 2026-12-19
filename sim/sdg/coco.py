"""COCO detection files for the bolt datasets (F0 real, F1 synthetic). Pure Python.

One format for both sets, so the F2 detector reads real and synthetic data the same way:
`images`, `annotations` (bbox = [x, y, w, h] in pixels, top-left origin) and `categories`
with fixed ids from `bolted_joint.CLASSES`.
"""

from __future__ import annotations

import json
from collections.abc import Sequence
from dataclasses import dataclass, field
from pathlib import Path

from sim.sdg.bolted_joint import CLASSES

CATEGORIES = [{"id": i + 1, "name": c, "supercategory": "bolt"} for i, c in enumerate(CLASSES)]
CATEGORY_ID = {c["name"]: c["id"] for c in CATEGORIES}


@dataclass
class Coco:
    info: dict = field(default_factory=dict)
    images: list[dict] = field(default_factory=list)
    annotations: list[dict] = field(default_factory=list)
    skipped: dict[str, int] = field(default_factory=dict)

    def add_image(self, file_name: str, width: int, height: int, **extra) -> int:
        image_id = len(self.images) + 1
        self.images.append(
            {"id": image_id, "file_name": file_name, "width": width, "height": height, **extra}
        )
        return image_id

    def add_box(
        self,
        image_id: int,
        label: str,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        min_side_px: float = 4.0,
        **extra,
    ) -> bool:
        """Add one box. Unknown classes and boxes thinner than `min_side_px` are only counted."""
        if label not in CATEGORY_ID:
            self.skipped["unknown_class"] = self.skipped.get("unknown_class", 0) + 1
            return False
        w, h = x1 - x0, y1 - y0
        if w < min_side_px or h < min_side_px:
            self.skipped["too_small"] = self.skipped.get("too_small", 0) + 1
            return False
        self.annotations.append(
            {
                "id": len(self.annotations) + 1,
                "image_id": image_id,
                "category_id": CATEGORY_ID[label],
                "bbox": [round(x0, 2), round(y0, 2), round(w, 2), round(h, 2)],
                "area": round(w * h, 2),
                "iscrowd": 0,
                **extra,
            }
        )
        return True

    def to_dict(self) -> dict:
        return {
            "info": self.info,
            "images": self.images,
            "annotations": self.annotations,
            "categories": CATEGORIES,
        }

    def write(self, path: Path) -> Path:
        path.write_text(json.dumps(self.to_dict(), indent=1), encoding="utf-8")
        return path


def runs_to_rle(height: int, width: int, change_at: Sequence[int], first: int) -> dict:
    """COCO uncompressed RLE from a binary mask given as run boundaries.

    The mask is flattened in column-major (Fortran) order, as COCO expects; `change_at` are
    the flat indices where the value changes and `first` is the value of pixel 0. COCO counts
    always start with a run of zeros (possibly empty).
    """
    bounds = [0, *change_at, height * width]
    counts = [b - a for a, b in zip(bounds, bounds[1:], strict=False)]
    if first:
        counts = [0, *counts]
    return {"size": [height, width], "counts": counts}


def mask_to_rle(mask: Sequence[Sequence[int]]) -> dict:
    """Reference implementation on nested lists (rows of 0/1); used by the tests."""
    h, w = len(mask), len(mask[0])
    flat = [mask[r][c] for c in range(w) for r in range(h)]
    change = [i for i in range(1, len(flat)) if flat[i] != flat[i - 1]]
    return runs_to_rle(h, w, change, flat[0])


def rle_area(rle: dict) -> int:
    return sum(rle["counts"][1::2])


def _pct(values: Sequence[float], q: float) -> float:
    s = sorted(values)
    if not s:
        return 0.0
    k = (len(s) - 1) * q / 100
    lo = int(k)
    hi = min(lo + 1, len(s) - 1)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def stats(doc: dict) -> dict[str, object]:
    """Counts per class, boxes per image, box size (sqrt of area) percentiles."""
    names = {c["id"]: c["name"] for c in doc["categories"]}
    per_class = {n: 0 for n in names.values()}
    per_image: dict[int, int] = {img["id"]: 0 for img in doc["images"]}
    sizes = []
    for a in doc["annotations"]:
        per_class[names[a["category_id"]]] += 1
        per_image[a["image_id"]] = per_image.get(a["image_id"], 0) + 1
        sizes.append(a["area"] ** 0.5)
    counts = list(per_image.values())
    return {
        "images": len(doc["images"]),
        "boxes": len(doc["annotations"]),
        "per_class": per_class,
        "images_with_class": {
            n: len({a["image_id"] for a in doc["annotations"] if names[a["category_id"]] == n})
            for n in names.values()
        },
        "boxes_per_image": {"min": min(counts, default=0), "max": max(counts, default=0)},
        "box_size_px": {q: round(_pct(sizes, q), 1) for q in (5, 50, 95)},
    }


def dataset_card(metrics: dict) -> str:
    """Markdown card of a generated set: what it is, how to rebuild it, what is in it."""
    st = metrics["dataset"]
    rows = "\n".join(
        f"| {c} | {st['per_class'][c]} | {st['images_with_class'][c]} |" for c in st["per_class"]
    )
    return f"""# Synthetic bolt defects (F1)

Rendered with NVIDIA Isaac Sim 6.2 Replicator by `sim/sdg/generate.py`.

- Rebuild: `python.bat -m sim.sdg.generate --frames {metrics["frames"]} --seed {metrics["seed"]}`
- Images: {st["images"]}, {metrics["resolution"][0]} x {metrics["resolution"][1]} PNG,
  {metrics["rt_subframes"]} RTX subframes, {metrics["seconds_per_frame"]["median"]} s per frame
- Boxes: {st["boxes"]} tight (visible part) boxes, COCO `annotations.json`;
  {st["boxes_per_image"]["min"]}-{st["boxes_per_image"]["max"]} per image;
  box side (sqrt of area) p5 / p50 / p95: {st["box_size_px"][5]} / {st["box_size_px"][50]} /
  {st["box_size_px"][95]} px
- Randomized per frame: bolt grid and defects, plate paint, camera distance 0.25-0.8 m and
  angle 35-90 deg to the plate, roll +-12 deg, dome and sun light, colour temperature 3000-6500 K

| Class | Boxes | Images with it |
|-------|------:|---------------:|
{rows}

Classes follow the real evaluation set (SDNET 2025, F0). The real test images are never used
to choose these parameters.
"""
