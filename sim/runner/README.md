# J · Headless Runner and regression

Single entry point for headless runs; JSON metrics; regression against a committed baseline.

Roadmap: F0.1 Smoke test · F0.3 CI · J1 Runner + regression

## Smoke test (F0.1)

Starts Isaac Sim, creates a new stage with a ground plane, plays the timeline and steps
`--warmup` + `--frames` frames (physics step → render → app update), then writes `metrics.json`.

```powershell
D:\apps\nvidia\isaac-sim-6.2.0\python.bat -m sim.runner.smoke            # headless
D:\apps\nvidia\isaac-sim-6.2.0\python.bat -m sim.runner.smoke --gui      # with window
```

Options: `--frames 300`, `--warmup 10`, `--physics-dt 0.01667`, `--out <dir>`
(default `<MEDIA_ROOT>/runs/smoke/<timestamp>`, `MEDIA_ROOT` from `.env` via `pipeline/config.py`).

Files:
- `smoke.py`: Kit-dependent entry point; Kit modules are imported only after `SimulationApp` starts.
- `metrics.py`: pure helpers (summary stats, output dir, JSON writer), unit-tested in the repo venv.

APIs used (Isaac Sim 6.2 Experimental core API, as in
`standalone_examples/tutorials/getting_started/getting_started.py`):
`isaacsim.SimulationApp`, `isaacsim.core.experimental.utils.{stage,app}`,
`isaacsim.core.experimental.objects.GroundPlane`,
`isaacsim.core.simulation_manager.SimulationManager`,
`isaacsim.core.rendering_manager.RenderingManager`.
`isaacsim.core.api` (`World`) ships under `extsDeprecated/` in 6.2 and is not used.

### Metrics

RTX 4070 Ti 12 GB, Ryzen 9 7950X, Isaac Sim 6.2.0-rc.14, Kit 110.4.0, USD 0.25.11.
300 frames after 10 warm-up frames, physics dt 1/60 s, default renderer, empty stage + ground plane.

| Metric | Headless | GUI |
|--------|---------:|----:|
| Startup, warm cache (s) | 11.5–17.3 | 17.0 |
| Startup, first run ever (s) | 130.2 | — |
| Stage setup (s) | 0.69 | 0.71 |
| Frame mean / p50 / p95 (ms) | 24.8 / 23.9 / 28.3 | 25.2 / 24.5 / 30.8 |
| Physics step mean / p95 (ms) | 2.32 / 3.23 | 2.10 / 2.91 |
| Warm-up frame max (ms) | 207 | 6255 |

Notes:
- The first run compiles shaders and fills caches: startup 130 s vs 11–17 s afterwards.
- Warm-up frames are reported separately: a single multi-second first frame inflated the mean
  above p95 before they were split out.
- Frame time varies between runs (p50 13.7–24.5 ms across five runs) because the GPU also drives
  the desktop; compare p50/p95 from runs on an idle machine.
- Rendering dominates: physics is ~9% of the frame on an empty stage.

## CI (F0.3)

`.github/workflows/ci.yml` runs on every push to `main` and on pull requests: Ubuntu, Python 3.12,
`pip install -e .[dev]` (usd-core, no GPU, no Kit), `ruff check`, `ruff format --check`,
`pytest -m "not isaac"`. Isaac Sim runs (smoke, later the J1 runner) stay local.

| Metric | Value |
|--------|------:|
| First run (2026-12-18) | success |
| Tests | 22 passed, 0 skipped |
| Wall time | ~13 s |

## Runner and regression (J1)

One entry point for the cell tasks, one metrics format, one regression check:

```powershell
D:\apps\nvidia\isaac-sim-6.2.0\python.bat -m sim.runner.run --scene scenes/cell.usda --task coverage --out <dir>
python -m sim.runner.regress <dir>\metrics.json          # repo venv; exit 1 on regression
```

| Task | Module | What it measures |
|------|--------|------------------|
| `open` | `sim.cobot_cell.open_cell` (D1) | open time, prims, meshes, unresolved references, frame times |
| `coverage` | `sim.camera_coverage.run_coverage` (E1) | per-zone camera coverage, heatmaps |
| `trajectory` | `sim.cobot_cell.cobot_trajectory` (D2) | per-joint tracking error, USD-vs-URDF FK check |

Arguments after the runner's own go to the task (`--task coverage --sets baseline_2`,
`--task trajectory --modes feedforward --clip`). Each task module has `parse_args(argv)` and
`run(simulation_app, settings, args, out_dir) -> dict`; its own `main()` and the runner both
call `run`, so a task behaves the same either way.

**Metrics envelope** (`schema.py`, and the same rules as JSON Schema in
`run_metrics.schema.json`): `schema` (`factory-twin.run/1`), `task`, `scene` (repo-relative),
`started`, `status` (`ok` / `failed`, plus `error`), `timings` (`startup_s`, `task_s`,
`total_s`), `env` (Isaac Sim version from its `VERSION` file, Python, platform, git commit and
dirty flag), `metrics` (the task's own dict). The runner validates the envelope before writing
it. A task that raises, or an `open` run with unresolved references, still writes the
envelope with `status: failed` and exits 1.

**Regression** (`regress.py`, pure, runs in the venv and CI). A baseline in
`sim/runner/baselines/<task>.json` is a list of checks on dotted paths of the run document:
`equals`, `value` with `abs_tol` / `rel_tol` (pass if |Δ| ≤ max(abs, rel·|value|)), `max`,
`min`. `--write-baseline` builds one from a run with per-task rules (`regress.RULES`):

| Task | Checked | Tolerance |
|------|---------|-----------|
| `open` | prims, meshes, unresolved references, status | exact |
| `open` | open time | ≤ max(1 s, 5 × baseline) |
| `coverage` | grid samples; per zone: covered, at resolution, redundant | exact; ±0.5 pp |
| `coverage` | per zone: median best px/m | ±2 % |
| `trajectory` | trajectory duration | ±1 ms |
| `trajectory` | worst RMS / max, per-joint RMS | ±10 % (floor 0.02° / 0.05°) |
| `trajectory` | FK check | ≤ max(1 mm, 2 × baseline) |

Frame and step times are not checked: they depend on what else the GPU is doing (see F0.1).
Coverage and trajectory results are deterministic: two runs gave identical numbers.

**Deliberate change** (DoD): the same coverage run with `cam_ws` lowered from 3.0 m to 2.2 m
(a copy of `cameras.toml` passed with `--config`):

| Check (proposed_4) | Baseline | Run | Result |
|--------------------|---------:|----:|--------|
| Aisle redundant % | 75.88 | 85.12 | FAIL |
| Assembly at res % | 95.37 | 94.12 | FAIL |
| Assembly redundant % | 90.67 | 90.06 | FAIL |
| Assembly best px/m | 153.6 | 140.6 | FAIL |
| Workstation best px/m | 348.1 | 406.3 | FAIL |

21/26 checks pass, exit code 1. The unchanged run passes 26/26.

| Run | Startup (s) | Task (s) |
|-----|------------:|---------:|
| `open` | 10.6 | 1.2 |
| `coverage` (2 sets, views off) | 10.6 | 2.6 |
| `trajectory` (2 modes, no clip) | 10.4 | 14.3 |

Baselines were recorded with Isaac Sim 6.2.0-rc.14 at commit `79ebd85` plus the uncommitted D1–J1
work. CI runs the regression logic on the committed baselines (`tests/test_runner_regress.py`);
the Isaac runs themselves stay local.
