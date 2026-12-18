# Environment

## Machine (fill in during F0.1)

| Item | Value |
|------|-------|
| OS | Windows 11 |
| GPU / VRAM | TODO |
| NVIDIA driver | TODO |
| Isaac Sim | 6.2.0 (`D:\apps\nvidia\isaac-sim-6.2.0\`) |
| Kit SDK | TODO |
| USD version inside Isaac Sim | TODO (`pxr.Usd.GetVersion()`) |
| RAM | TODO |

Isaac Sim 6.x minimum: RTX 4080, 16 GB VRAM, 32 GB RAM. Below that, keep scenes light and run heavy dataset generation in the cloud (Isaac Launchable on Brev).

## Two Python environments

| Environment | Used for | How to run |
|-------------|----------|------------|
| Repo venv (Python 3.12) | Pure logic: validator, DES, telemetry adapters, MCP server, tests, CI | `py -3.12 -m venv .venv` → `.venv\Scripts\pip install -e .[dev]` → `pytest` |
| Isaac Sim Python | Anything importing `isaacsim`, `omni`, `carb` | `D:\apps\nvidia\isaac-sim-6.2.0\python.bat -m sim.runner.run ...` |

Rule: modules that import Kit live under `sim/` and `exts/`, import Kit lazily, and keep their core logic in pure functions that the repo venv can test.
Install `usd-core` in the venv at the same major USD version that Isaac Sim ships (check in F0.1).

## Data paths

Read from `.env` (copy `.env.example`). Scenes reference assets by search path (`@simready/<name>.usd@`);
`PXR_AR_DEFAULT_SEARCH_PATH` points at the asset roots.

## ROS 2 (from v0.2)

Isaac Sim 6.x on Windows uses native ROS 2 Jazzy installed via Pixi; the WSL2 route is deprecated.
Follow the Isaac Sim 6.2 "ROS 2 installation" page for the Pixi steps (Pixi ≥ 0.68, MSVC Build Tools 2022).

## External services (from v0.3)

- MQTT: Mosquitto on `localhost:1883`
- OPC UA: `asyncua` simulator on `opc.tcp://localhost:4840`
