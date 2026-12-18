# factory-twin

[![CI](https://github.com/orest-zarutskyi/factory-twin/actions/workflows/ci.yml/badge.svg)](https://github.com/orest-zarutskyi/factory-twin/actions/workflows/ci.yml)

Digital twin of a transformer assembly cell built on NVIDIA Omniverse / Isaac Sim 6.2:
CAD → USD, SimReady assets, cobot + human operator, camera coverage, synthetic data with a sim-to-real
experiment, ROS 2, discrete-event simulation, live telemetry, and an MCP agent over the twin.

Status: v0.1 in review: CAD ingest (A1–A2), SimReady validator and fixer (B1–B3), cell scene
with a UR10e from URDF (D1–D2), camera coverage (E1), headless runner with regression (J1).
Plan and progress: [docs/ROADMAP.md](docs/ROADMAP.md).

## Modules

| # | Module | Path | Scope |
|---|--------|------|-------|
| A | Ingest | `pipeline/ingest/` | CAD / scan → USD conversion and optimization |
| B | SimReady | `pipeline/simready/` | Validator, fixer, CI checks, comparison with NVIDIA `simready-validate` |
| C | Layout Evaluator | `exts/layout_evaluator/` | Omniverse Kit extension with a C++ core (pybind11) |
| D | Cobot Cell | `sim/cobot_cell/` | Cobot from URDF, human operator (RaviMo mocap), safety zones |
| E | Camera Coverage | `sim/camera_coverage/` | Camera FOV, coverage analysis, RTX LiDAR |
| F | Synthetic Data | `sim/sdg/` | Real held-out set, Replicator pipeline, sim-to-real |
| G | DES | `des/` | SimPy model of the assembly line |
| H | Telemetry | `telemetry/` | MQTT / OPC UA → USD prim attributes |
| I | ROS 2 Bridge | `sim/ros2_bridge/` | Cameras, LiDAR, TF, joint states; cobot commanded from ROS 2 |
| J | Runner + CI | `sim/runner/` | Headless runs, JSON metrics, regression, CI |
| K | Agent | `agent/` | MCP server over the twin + OpenUSD docs RAG |

Each module has its own README with metrics (load time, prim count, mAP, coverage).

## Setup

See [docs/ENVIRONMENT.md](docs/ENVIRONMENT.md). Short version:

```
copy .env.example .env
py -3.12 -m venv .venv
.venv\Scripts\pip install -e .[dev]
.venv\Scripts\pytest
```

Isaac Sim scripts run through Isaac Sim's own `python.bat`, not the system Python.

## Data layout (outside the repo)

| What | Where |
|------|-------|
| Isaac Sim | `D:\apps\nvidia\isaac-sim-6.2.0\` |
| USD assets (`USD_ROOT`) | `D:\root\library\usd\{cad_raw,converted,simready}` |
| Datasets (`DATASETS_ROOT`) | `D:\root\library\datasets\factory_twin\` |
| Models (`MODELS_ROOT`) | `D:\root\library\ai-models\factory_twin\` |
| Renders, videos, mocap | `D:\root\projects\personal\2026\factory_twin\` |

Data paths are read from `.env` via `pipeline/config.py`, never hardcoded. External assets and their licenses: `docs/DATA_SOURCES.md`.

## Repository rules

Only code, lightweight `.usda` scenes from `scenes/` and test fixtures from `tests/fixtures/` are committed.
Binary USD (`*.usd`, `*.usdc`, `*.usdz`), datasets, renders, models and videos stay out of git (see `.gitignore`).
