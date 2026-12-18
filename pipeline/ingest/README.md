# A · Ingest — CAD / scan → USD

Converts CAD (STEP) and later scans into USD, then optimizes them for real-time simulation.

Roadmap: A1 CAD → USD · A2 Optimize

| Code | Runs in | Role |
|------|---------|------|
| `sim/ingest/convert_cad.py` | Isaac Sim `python.bat` | headless CAD → USD with the HOOPS core converter, writes `metrics.json` |
| `pipeline/ingest/usd_stats.py` | repo venv or Isaac Sim | pure-`pxr` metrics of any USD asset (also a CLI) |
| `pipeline/ingest/optimize.py` | repo venv or Isaac Sim | A2: units, instancing, small parts, normals (also a CLI) |
| `sim/runner/viewport_fps.py` | Isaac Sim `python.bat` | viewport frame time of USD files, same lights and framing |

## Run

```powershell
# convert (Isaac Sim Python); output: <USD_ROOT>/converted/<name>/<name>.usd + metrics.json
D:\apps\nvidia\isaac-sim-6.2.0\python.bat -m sim.ingest.convert_cad "<file>.stp" --name transformador_trifasico

# options: --tess-lod 0..4 (default 2), --no-instancing, --out-dir <dir>

# metrics of any USD file (repo venv)
.venv\Scripts\python -m pipeline.ingest.usd_stats <file>.usd --json metrics.json
```

Converter: `omni.kit.converter.hoops_core` 512.2.1 (bundled by `omni.kit.converter.cad` 209.7.1,
Isaac Sim 6.2). The script uses the extension's preferred API,
`get_instance().create_converter_task(input, output, HoopsOptions().toArgs())`
(see `docs/SKILL.md` and `config/python_api.md` in the extension folder). Options:
monolithic layer (`compositionStyle = eNone`), instanceable references for repeated parts,
hidden CAD entities omitted, USD Preview Surface materials. Units and up axis are kept as the
CAD file defines them; normalizing them is A2.

## Metrics

**Counting.** *Unique* = geometry stored once (stage without descending into instances, plus
each prototype once). *Drawn* = what the renderer draws, every instance expanded. Open time is
`Usd.Stage.Open` with all payloads loaded (composition only, no rendering).

### A1 — "Transformador Trifásico" STEP → USD

Source: `TRANSFORMADOR (STEP).stp`, 5.65 MB, AP214 from Inventor 2012, 95 products, 88 solids
(see `docs/DATA_SOURCES.md`). Machine: see `docs/ENVIRONMENT.md`. 2026-12-18.

| Tessellation | Convert | File size | Prims unique / drawn | Meshes unique / drawn | Triangles unique / drawn | Open time |
|--------------|---------|-----------|----------------------|-----------------------|--------------------------|-----------|
| 0 extra low  | 1.88 s | 0.85 MB | 816 / 1541 | 88 / 250 | 48 246 / 88 139 | 6 ms |
| 1 low        | 1.64 s | 1.25 MB | 816 / 1541 | 88 / 250 | 74 116 / 147 874 | 5 ms |
| **2 medium** (default, kept) | 1.93 s | 2.09 MB | 816 / 1541 | 88 / 250 | 130 246 / 266 665 | 6 ms |
| 3 high       | 2.48 s | 3.62 MB | 816 / 1541 | 88 / 250 | 240 120 / 472 702 | 6 ms |
| 4 extra high | 3.34 s | 5.54 MB | 816 / 1541 | 88 / 250 | 385 988 / 703 446 | 6 ms |
| 2, no instancing | 1.41 s | 2.09 MB | 790 / 790 | 250 / 250 | 266 665 / 266 665 | 4 ms |

Kept asset (LOD 2): one `.usd` layer, default prim `/transformador_trifasico`, Z-up,
`metersPerUnit = 0.001`, 247 instances of 85 prototypes, 9 materials. Kit startup before the
conversion: 11.3 s. Open time in the repo venv (`usd-core` 25.11): 35 ms.

### A2 — optimization (before / after)

```powershell
# repo venv; writes <name>_opt.usd next to the input and a report with before/after stats
.venv\Scripts\python -m pipeline.ingest.optimize <in>.usd <out>.usd --scale-fix 10 --min-part-size 0.01 --json optimize_report.json

# viewport frame time, Isaac Sim Python (same lights and camera framing for every file)
D:\apps\nvidia\isaac-sim-6.2.0\python.bat -m sim.runner.viewport_fps before.usd after.usd before.usd after.usd --baseline
```

Steps (`pipeline/ingest/optimize.py`): bake units into the geometry (`metersPerUnit = 1`, Z-up
kept), merge instancing sources with identical geometry and materials, deactivate parts below a
size threshold, remove invalid normals. Output:
`USD_ROOT/converted/transformador_trifasico/transformador_trifasico_opt.usd`.

| | Before (A1 output) | After A2 |
|---|---|---|
| Units / up axis | mm (`metersPerUnit` 0.001), Z | m (`metersPerUnit` 1), Z |
| Bounding box | 0.165 × 0.099 × 0.178 m | **1.645 × 0.988 × 1.775 m** (scale fix ×10) |
| Prims unique / drawn | 816 / 1541 | 768 / 1541 |
| Meshes unique / drawn | 88 / 250 | 80 / 250 |
| Triangles unique / drawn | 130 246 / 266 665 | 129 250 / 266 665 |
| Instancing prototypes (247 instances) | 85 | **77** (8 duplicate sources merged) |
| Parts dropped (< 10 mm) | — | 0 (smallest part: 20 mm) |
| Invalid normals | — | 0 of 88 meshes |
| File size | 2.09 MB | 2.09 MB |
| Open time, `usd-core`, median of 10 | 3.7 ms | 3.5 ms |
| Open time in Kit (`open_stage` + 1 update) | 0.23–0.30 s | 0.23–0.30 s |
| Viewport frame time, 1920×1080, RealTimePathTracing | 4.8–5.6 ms (178–208 FPS) | 4.9–5.6 ms (178–203 FPS) |

Viewport: two runs of four measurements each (before, after, before, after), 300 frames after
120 warm-up frames, headless, RTX 4070 Ti. An empty stage with the same lights renders in
4.1–4.7 ms.

**What the numbers say.** The visible gain of A2 is correctness, not speed: the asset is now
at real size in metres, which physics, the cobot cell (D) and camera coverage (E) need. Merging
duplicates removes 8 prototypes and 8 unique meshes. File size does not change, because the
crate format already stored the identical point arrays once. Frame time does not change either:
the whole transformer costs at most about 1 ms over an empty stage, so at 267 k triangles the
GPU is not the bottleneck, and the difference between before and after is within the
run-to-run noise (about 0.5 ms). The size threshold drops nothing at 10 mm on purpose: the
smallest parts are M16 bolts and nuts (20–46 mm), which the defect detector (F) needs. With
50 mm, 34 parts and 33 k drawn triangles (12%) would go.

## Findings

- **The model is about 10× too small.** Bounding box: 0.165 × 0.099 × 0.178 m. A three-phase
  distribution transformer is about 1–2 m, and the fasteners in the assembly are M1.6–M3, which
  ×10 gives the usual M16–M30. The STEP file declares millimetres, so the author most likely
  modelled in centimetres. Confirmed in A2: the part named `…MetricM16x21` (an M16×21 bolt)
  measures 3.2 mm before the fix and 32 mm after it. A2 fixes the scale (×10, then
  `metersPerUnit = 1`).
- **Mirrored copies are separate parts.** Eight pairs of parts (`…_MIR…`, and a DIN 125 and an
  ISO 7089 washer, which are the same washer) have identical geometry but separate instancing
  sources, each with its own copy of its material under its own `Looks`. A2 compares bindings
  relative to the source, so such copies are recognized as equal and merged.
- **The viewport grid skews frame-time measurements.** It is drawn in stage units, so a mm
  asset gets a dense grid and a m asset a sparse one. The first measurement showed a false 14%
  speed-up for the optimized asset. `sim.runner.viewport_fps` hides the grid and adds the same
  dome and distant light for every file.
- **Instancing barely changes the file size** (2.091 vs 2.088 MB). Without instancing the
  converter still keeps each part's mesh in local coordinates, so the repeated point arrays are
  identical, and the `.usdc` crate format stores identical arrays once. Instancing still matters
  at runtime: Kit loads 88 meshes instead of 250 and shares them between instances.
- From LOD 0 to LOD 4 the triangle count grows about 8×, while conversion stays below 3.5 s.
  Medium is kept as the default: 267 k drawn triangles is a small budget for the 12 GB GPU.
  A local viewport capture in A2 shows smooth porcelain bushings and radiator pipes at LOD 2.
- `pxr` in Isaac Sim's Python can be imported only after `SimulationApp` has started. Kit
  modules and `pipeline.ingest.usd_stats` are therefore imported inside `main()`.
- `omni.kit.converter.cad` starts the Kit HTTP service. Its default port 8011 falls inside a
  Windows-reserved TCP range, so Kit exits with code 1. `sim.runner.kit.app_config` moves the
  service to `KIT_HTTP_PORT` (8611) on 127.0.0.1.

Renders and screenshots of this model are not published until the author's written permission
is recorded in `docs/DATA_SOURCES.md`.
