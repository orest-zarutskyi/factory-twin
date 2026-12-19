# F · Synthetic Data — Replicator, defect dataset, sim-to-real

Real held-out evaluation set first, then Replicator generation with domain randomization, then the sim-to-real experiment.

Roadmap: F0 Real evaluation set · F1 Replicator SDG · F2 Sim-to-real experiment

## F0 · Real evaluation set

SDNET 2025 (CC BY 4.0, see `docs/DATA_SOURCES.md`). Its download sits behind a Cloudflare
browser check, so it has to be fetched by hand: `Download All` on
https://data.mendeley.com/datasets/cxnj6cp4rb/1, saved as
`<DATASETS_ROOT>/real_eval/sdnet2025/Dataset.zip` (3 044 451 136 bytes, SHA-256
`5be49a5ac5fa9c7ea5b3d0de03eca8b9f3d4f337b96a89c4c7f9d7ecce385ec0`). Not done yet.

## F1 · Synthetic bolt defects (in progress)

```powershell
D:\apps\nvidia\isaac-sim-6.2.0\python.bat -m sim.sdg.generate --frames 200 --seed 0
python -m sim.sdg.bolted_joint -o joint.usda --seed 7   # one joint, to look at (repo venv)
```

- **The scene: a procedural bolted joint** (`bolted_joint.py`, pure usd-core).
  - A painted 12 mm plate carries a 1×2 to 3×2 grid of M20 bolts, nuts and washers.
  - Each bolt is `fixed`, `loosened` (nut and washer backed off 4–12 mm, more thread
    showing), `missing` (an empty 22 mm hole) or `corroded` (rust material plus a rust stain).
  - These are the classes of the real set.
  - The class mix is balanced on purpose (0.4 / 0.2 / 0.2 / 0.2): in the real set fixed bolts
    dominate.
  - Each bolt Xform carries `SemanticsLabelsAPI:class`. The plate is labelled under its own
    `part` taxonomy, so it gets no box.
- **Randomization** (`randomize.py`, pure, seeded): frame *i* of seed *s* is always the same.
  - The joint and the plate paint (6 colours).
  - The camera: 0.25–0.8 m away, 35–90° to the plate, roll ±12°, aim point jittered.
  - The light: dome 150–600, sun 0–900 at a random direction, colour temperature 3000–6500 K.
- **Capture** (`generate.py`, Kit):
  - Replicator renders one render product at 1024 × 768 (4:3, like the phone photos), with
    4 RTX subframes.
  - The `rgb` and `bounding_box_2d_tight` annotators supply the images and boxes.
  - The boxes cover only the visible part of each bolt.
  - The COCO file is written by `coco.py`, the same format F0's real set will use.

Set `0-200` (`<DATASETS_ROOT>/synthetic/bolts/0-200`, 129 MB, not in git):

| | |
|---|---:|
| Images | 200 |
| Boxes | 793 (30 of the 823 planned bolts fell outside the frame) |
| fixed / loosened / missing / corroded | 319 / 170 / 137 / 167 |
| Boxes per image | 1–6 |
| Box side, p5 / p50 / p95 | 23 / 58 / 142 px |
| Render, median per frame | 0.072 s (RTX 4070 Ti) |
| Whole run, incl. Isaac Sim startup | 36 s |

Left for F1:
- materials: MDL / OmniPBR swaps, real rust and paint textures;
- the scene: distractors (other parts, tools, cables) and the bolt head side seen from behind;
- annotations: instance segmentation in COCO;
- documentation: a sample-image strip in this README;
- the dataset card is written next to each set (`dataset_card.md`).

## Results (F2)
| Training data | mAP50 | mAP50-95 | Notes |
|---------------|-------|----------|-------|
| real-only N=25 | | | |
| synthetic-only | | | |
| synthetic + 25 real | | | |
