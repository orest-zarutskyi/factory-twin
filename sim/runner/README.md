# J · Headless Runner and regression

Single entry point for headless runs; JSON metrics; regression against a committed baseline.

Roadmap: F0.1 Smoke test · J1 Runner + regression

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

## Run (J1)
`D:\apps\nvidia\isaac-sim-6.2.0\python.bat -m sim.runner.run --scene scenes/cell.usda --task coverage --out <dir>`
