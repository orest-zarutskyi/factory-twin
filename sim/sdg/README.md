# F · Synthetic Data — Replicator, defect dataset, sim-to-real

Real held-out evaluation set first, then Replicator generation with domain randomization, then the sim-to-real experiment.

Roadmap: F0 Real evaluation set · F1 Replicator SDG · F2 Sim-to-real experiment

## F0 · Real evaluation set

SDNET 2025 (CC BY 4.0, see `docs/DATA_SOURCES.md`). Its download sits behind a Cloudflare
browser check, so it has to be fetched by hand: `Download All` on
https://data.mendeley.com/datasets/cxnj6cp4rb/1, saved as
`<DATASETS_ROOT>/real_eval/sdnet2025/Dataset.zip` (3 044 451 136 bytes, SHA-256
`5be49a5ac5fa9c7ea5b3d0de03eca8b9f3d4f337b96a89c4c7f9d7ecce385ec0`). Not done yet.

## F1 · Synthetic bolt defects

```powershell
D:\apps\nvidia\isaac-sim-6.2.0\python.bat -m sim.sdg.generate --frames 500 --seed 0
python -m sim.sdg.bolted_joint -o joint.usda --seed 7   # one joint, to look at (repo venv)
```

- **The scene: a procedural bolted joint** (`bolted_joint.py`, pure usd-core).
  - A painted 12 mm plate carries a 1×2 to 3×2 grid of M20 bolts, nuts and washers.
  - Each bolt is `fixed`, `loosened` (nut and washer backed off 4–12 mm, more thread
    showing), `missing` (an empty 22 mm hole) or `corroded` (rust material plus a rust stain).
  - These are the classes of the real set.
  - The class mix is balanced on purpose (0.4 / 0.2 / 0.2 / 0.2): in the real set fixed bolts
    dominate.
  - Each bolt Xform carries `SemanticsLabelsAPI:class`.
  - The plate and the distractors are labelled under their own `part` taxonomy, so they get no
    box: they are hard negatives.
- **Distractors.** 0–4 per frame, lying anywhere on the plate and allowed to cover bolts:
  loose nuts and washers, a spanner, a marker, a cable, a rag.
- **Materials.**
  - OmniPBR (the MDL that ships with Kit) for paint, rust, zinc and steel.
  - The textures are procedural (`textures.py`, seeded fractal noise; own assets, no licence):
    8 rust textures and 8 worn-paint textures per set.
  - The textures are projected in world space, so one tile has the same size on the plate and
    the backdrop (implicit prims carry no UVs).
  - Previews of the distractors and the hole use UsdPreviewSurface.
- **Randomization** (`randomize.py`, pure, seeded): frame *i* of seed *s* is always the same.
  - The joint.
  - Paint: 6 colours × the 8 wear textures, roughness 0.3–0.8.
  - Rust texture.
  - Backdrop: steel, cloth or black.
  - Distractors.
  - Camera: 0.25–0.8 m away, 35–90° to the plate, roll ±12°, aim point jittered.
  - Light: dome 150–600, sun 0–900 at a random direction, colour temperature 3000–6500 K.
- **Capture** (`generate.py`, Kit).
  - Replicator renders one render product at 1024 × 768 (4:3, like the phone photos), with
    4 RTX subframes.
  - Annotators: `rgb`, `bounding_box_2d_tight` (the visible part of each bolt) and
    `instance_segmentation`.
  - Boxes and masks are matched by prim path. The masks go into COCO as uncompressed RLE
    (`segmentation`, `mask_area`).
  - `coco.py` writes the COCO file, in the format F0's real set will use.
  - Every set gets a `dataset_card.md`.

Set `0-500` (`<DATASETS_ROOT>/synthetic/bolts/0-500`, 298 MB, not in git):

| | |
|---|---:|
| Images | 500 |
| Boxes, each with an instance mask | 1 961 (of 2 086 planned bolts: the rest are out of frame or hidden under a distractor) |
| fixed / loosened / missing / corroded | 807 / 413 / 362 / 379 |
| Images containing the class | 424 / 286 / 258 / 267 |
| Boxes per image | 1–6 |
| Box side, p5 / p50 / p95 | 23 / 57 / 131 px |
| Render, median per frame | 0.18 s (RTX 4070 Ti, 3 annotators, OmniPBR) |
| Whole run, incl. Isaac Sim startup and MDL compile | 140 s |

How it changed during the work:
- **First version** (UsdPreviewSurface, no distractors, boxes only): 0.07 s per frame.
- **OmniPBR, masks and distractors** cost 0.11 s per frame more.
- **Paint wear.** The first wear textures came out as large dark blotches ("camouflage"), and
  with object-space projection they tiled at a different size on the 4 m backdrop. The fix:
  smaller, lighter chips and world-space projection.

Not yet in F1, to add after the first F2 run shows what matters:
- bolts seen from the head side;
- camera blur and noise;
- real-photo backgrounds;
- MDL materials beyond OmniPBR.

## Results (F2)
| Training data | mAP50 | mAP50-95 | Notes |
|---------------|-------|----------|-------|
| real-only N=25 | | | |
| synthetic-only | | | |
| synthetic + 25 real | | | |
