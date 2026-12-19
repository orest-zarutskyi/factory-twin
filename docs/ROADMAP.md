# Factory Twin — Roadmap

Digital twin of a transformer assembly cell on NVIDIA Omniverse / Isaac Sim 6.2.
This file is the single source of truth for what to build next. Work one task ID at a time.

Status legend: `[ ]` not started · `[~]` in progress · `[x]` done (exam passed) · `[-]` dropped

Effort estimates assume ~25 h/week. Each version ends with a release: module READMEs with metrics,
a short video, and passed exams (`docs/exams/`).

## Open questions (resolve before or during v0.0)

| # | Question | Blocks |
|---|----------|--------|
| Q1 | Which GPU / VRAM runs Isaac Sim 6.2? Minimum spec is RTX 4080 / 16 GB; on 12 GB keep sensor counts low and move dataset generation to the cloud. → **RTX 4070 Ti 12 GB** (below spec), see `docs/ENVIRONMENT.md` | E2, F1 |
| Q2 | Source and license of the transformer CAD (STEP) → **GrabCAD "Transformador Trifásico"** (oil-immersed, 95 products, STEP AP214), public display after written permission from the author, see `docs/DATA_SOURCES.md` | A1 |
| Q3 | Real evaluation images for the defect detector (own photos of a physical mock-up, or a licensed public set) → **SDNET 2025 bolts/nuts, CC BY 4.0** | F0 |
| Q4 | Which cobot model (URDF source + license) → **UR10e** (UR ROS 2 description 3.6.1, BSD-3) + Robotiq 2F-140 | D2 |
| Q5 | Real weekly hours — rescale the estimates below | all |

Record answers in `docs/DATA_SOURCES.md` (data, licenses) and `docs/ENVIRONMENT.md` (machine).

---

## v0.0 — Foundation (~1 week)

- [~] **F0.1 Environment check** (4 h)
  - `sim/runner/smoke.py`: `SimulationApp` headless → new stage → ground plane → step 300 frames → write `metrics.json` (startup s, mean step ms).
  - Fill the "Machine" table in `docs/ENVIRONMENT.md`: GPU, VRAM, driver, Isaac Sim / Kit version, USD version (`pxr.Usd.GetVersion()` inside `python.bat`).
  - DoD: script runs headless and in GUI; numbers recorded.
- [~] **F0.2 Tooling** (4 h)
  - `pipeline/config.py`: loads `.env` (see `.env.example`), typed settings, fails loudly on missing paths.
  - Repo venv (Python 3.12) with `pip install -e .[dev]`; `ruff` and `pytest` configured in `pyproject.toml`.
  - DoD: `ruff check .` clean, `pytest` green, config has tests.
- [~] **F0.3 CI** (2 h)
  - `.github/workflows/ci.yml`: ruff + pytest on ubuntu-latest with `usd-core` (no GPU, no Kit). Tests marked `isaac` are skipped in CI.
  - DoD: green run on the first push.
- [~] **F0.4 Data sources** (3 h, needs Q2–Q4)
  - `docs/DATA_SOURCES.md`: every external asset (CAD, URDF, mocap, images, HDRIs) with URL, license, where it is stored.
  - DoD: no asset enters `USD_ROOT` without a row here.

## v0.1 — Vertical slice (~4 weeks) → first showcase

Goal: one asset goes CAD → SimReady USD → scene with a cobot → camera coverage, all runnable headless.

- [~] **A1 CAD → USD** (8 h)
  - Convert one cell asset (e.g. workstation or core/coil sub-assembly) from STEP with the Isaac Sim CAD Converter (`omni.kit.converter.cad`) in a headless script. Fallbacks: Kitless `usd-convert-cad`, or Houdini.
  - Output to `USD_ROOT/converted`. Metrics: prim count, mesh count, triangles, file size, open time.
  - DoD: script + metrics table in `pipeline/ingest/README.md`.
- [~] **A2 Optimize** (8 h)
  - Units and axes (`metersPerUnit = 1`, Z-up), instance repeated parts (bolts, washers) via instanceable references or `PointInstancer`, drop parts below a size threshold, fix normals.
  - DoD: before/after table (prims, triangles, open time, viewport FPS).
- [~] **B1 SimReady validator core** (12 h)
  - Pure `pxr` (usd-core), importable without Kit. CLI: `python -m pipeline.simready.validate <asset> --json report.json`.
  - ≥ 10 rules, each with an ID; reuse NVIDIA SimReady Foundation IDs where a rule matches (e.g. `SL.003` labels use `SemanticsLabelsAPI`, `SL.TIME.001` no time samples on labels). Groups: stage (units, up axis, defaultPrim), geometry (extents, degenerate faces), physics (CollisionAPI on renderable meshes or a proxy, MassAPI on rigid bodies), semantics, materials bound, relative asset paths.
  - One broken fixture per rule in `tests/fixtures/` + a test.
  - DoD: all rules tested, runs in CI.
- [~] **B2 Fixer** (6 h)
  - `--fix`: colliders (convex decomposition for dynamic parts, mesh/none for static), mass from density table, class labels from a name map, physics material.
  - DoD: fixed assets pass B1; diff summary printed.
- [~] **B3 Compare with official validator** (4 h)
  - Run NVIDIA `simready-validate` (e.g. `Robotics-Prop` profile) on the same assets; table of agreements/differences in `pipeline/simready/README.md`.
- [~] **D1 Cell scene** (6 h)
  - `scenes/cell.usda`: sublayers for layout, lighting, assets. Assets referenced by search path (`@simready/<name>.usd@`), resolved via `PXR_AR_DEFAULT_SEARCH_PATH` from `.env` — no absolute paths in scenes.
  - DoD: opens in GUI and via the headless runner.
- [~] **D2 Cobot from URDF** (10 h)
  - Import the cobot URDF with the Isaac Sim URDF importer, tune joint drives, play a scripted joint trajectory.
  - DoD: joint tracking error table (per joint, RMS), 10 s clip.
- [~] **E1 Camera coverage v1** (10 h)
  - Cameras from config; coverage of floor and workstation zones on a grid (raycasts or depth renders); heatmap PNG.
  - DoD: coverage % per zone in `metrics.json` + heatmap.
- [~] **J1 Headless runner** (6 h)
  - Single entry: `python.bat -m sim.runner.run --scene scenes/cell.usda --task coverage --out <dir>`; JSON metrics schema; `sim/runner/regress.py` compares to a committed baseline with tolerances.
  - DoD: regression script fails on a deliberate change.
- [ ] **R0.1 Release v0.1**: module READMEs with metrics, 60–90 s video, exams A1–J1 passed, tag `v0.1`.
  - Video: `python.bat -m sim.release.make_video` (69 s, placeholder transformer; `--model cad` once the author's permission is recorded). Left: exams, tag.

## v0.2 — Data and ROS 2 (~4–5 weeks)

- [ ] **F0 Real evaluation set first** (8 h, needs Q3)
  - SDNET 2025 has to be downloaded by hand (Cloudflare check on Mendeley): see `sim/sdg/README.md`.
  - Defect classes (e.g. missing bolt, misaligned clamp, foreign object). 100–300 real images, labeled, held out. Dataset card. Never used for tuning synthetic parameters.
- [~] **E2 RTX LiDAR + depth + synchronized capture** (8 h)
  - Multi-sensor capture through Replicator; check timestamps are aligned.
- [~] **F1 Replicator SDG** (14 h)
  - Done: procedural bolted joint, OmniPBR + procedural textures, distractors, COCO boxes + RLE masks, seeds, dataset card; set `0-500`. Exam: `docs/exams/F1.md`.
  - Randomize lighting, materials (MDL / OmniPBR swaps), poses, camera jitter, distractors; COCO boxes + segmentation; fixed seeds; dataset card (counts, class balance, seconds per frame).
- [ ] **F2 Sim-to-real experiment** (12 h)
  - Detector (note: Ultralytics YOLO is AGPL-3.0 — affects repo license; RT-DETR via an Apache-licensed implementation is an alternative).
  - Runs: real-only N, synthetic-only, synthetic + N real for N ∈ {25, 50, 100}. mAP50 / mAP50-95 per class on the held-out real set; plot; failure analysis.
- [ ] **I1 ROS 2 bridge** (10 h)
  - Windows: native ROS 2 Jazzy via Pixi (the Isaac Sim 6.x path; WSL2 is deprecated). Publish `/clock`, camera image + info, LiDAR `PointCloud2`, TF, `joint_states`. Commit an RViz2 config.
  - DoD: RViz2 screenshot; `ros2 topic hz` numbers in README.
- [ ] **I2 Cobot commanded from ROS 2** (6 h)
  - Small Python node sends a joint trajectory; Isaac Sim executes it.
- [ ] **D3 Operator from mocap + safety** (14 h)
  - Retarget a RaviMo clip to an Isaac Sim human character; operator performs the heavy-part workflow.
  - Speed-and-separation monitoring: cobot slows/stops by distance. Log minimum distance and stop count.
- [ ] **R0.2 Release v0.2**

## v0.3 — Industrial layer (~4 weeks)

- [ ] **G1 SimPy line model** (8 h): stations, operators, cobot, buffers; throughput, utilization, WIP; tests.
- [ ] **G2 Calibrate from simulation** (4 h): cycle times measured in D/E feed the DES; compare "with cobot" vs "without".
- [ ] **C1 Kit extension: Layout Evaluator UI** (12 h): `omni.ui` panel; pick a layout variant (USD variantSet); run coverage (E), reach and aisle-clearance checks, DES throughput (G); score table.
- [ ] **C2 C++ core via pybind11** (12 h): clearance/reach grid in C++; standalone module built with scikit-build-core (MSVC), loaded by the extension; Python vs C++ benchmark table.
- [ ] **H1 Telemetry: MQTT → USD** (8 h): Mosquitto + simulated PLC publisher → attributes under a `twin:` namespace; viewport status colors; update rate and latency metrics.
- [ ] **H2 OPC UA source** (4 h): `asyncua` server simulator behind the same adapter interface.
- [ ] **R0.3 Release v0.3**

## v0.4 — AI layer and polish (~2–3 weeks)

- [ ] **K1 MCP server over the twin** (10 h): tools — list assets/prims, run validator, coverage for a camera set, run a DES scenario. Works headless.
- [ ] **K2 OpenUSD docs RAG as a tool** (6 h): reuse `openusd-docs-assistant`; explain validator failures with citations.
- [ ] **P1 Polish** (8 h): top-level README with architecture diagram and results; "Isaac Sim 5.x → 6.x notes"; 2-minute video.
- [ ] **P2 NCP-OUSD certification**.
- [ ] **R0.4 Release v0.4**

## Backlog (not before v0.4)

SimReady semantics: `wikidata_qcode` labels next to `class` (a `qcode` per part in the fixer profile, Q-codes checked on wikidata.org), so the official SL.001 passes (found in B3) · Docker/Linux headless in the cloud · Isaac Lab small task · Cosmos Transfer augmentation · MJCF/Gazebo export · Kit app streaming · scan → USD via NuRec / Gaussian splats · Houdini Solaris procedural asset variants.

---

## Why these modules — job mapping

| Module | Hiring signal it answers |
|--------|--------------------------|
| A Ingest, B SimReady | GlobalLogic IRC307155 (CAD/PLM → OpenUSD, SimReady assets); SimReady Asset Validation Specialist roles; SoftServe Omniverse |
| C Layout Evaluator | Kit extensions + C++ (GlobalLogic, SoftServe) |
| D Cobot Cell | Isaac Sim + URDF + articulations; mocap → robot retargeting (humanoid sim roles) |
| E Camera Coverage | "Model camera sightlines and FOV" (GlobalLogic IRC307155); RTX sensors (Isaac Sim Developer roles) |
| F SDG | Replicator, synthetic datasets, sim-to-real (Isaac Sim / SDG roles, defense CV) |
| G DES | Discrete-event simulation (SoftServe, GlobalLogic nice-to-have) |
| H Telemetry | Shop-floor telemetry into the twin; MQTT / OPC UA (Grid Dynamics, EY) |
| I ROS 2 | ROS 2 bridge, TF, RViz2 (Isaac Sim Developer roles) |
| J Runner + CI | Headless, regression tests, CI (Isaac Sim Developer, Persona-type roles) |
| K Agent | AI agents / MCP around simulation (NVIDIA asks for agent skills) |
