# Environment

## Machine (recorded in F0.1, 2026-12-18)

| Item | Value |
|------|-------|
| OS | Windows 11 Pro, build 26300 |
| CPU | AMD Ryzen 9 7950X (16 cores) |
| RAM | 64 GB |
| GPU / VRAM | NVIDIA GeForce RTX 4070 Ti, 12 GB |
| NVIDIA driver | 610.88 |
| Isaac Sim | 6.2.0-rc.14 (build release.52805), `D:\apps\nvidia\isaac-sim-6.2.0\` (junction to `D:\root\pipeline\apps\isaac-sim`) |
| Kit SDK | 110.4.0 (`omni.kit.app.get_app().get_kit_version()`) |
| USD version inside Isaac Sim | 0.25.11 (`pxr.Usd.GetVersion()`) |
| Python inside Isaac Sim | 3.12.14 |

Isaac Sim 6.x minimum: RTX 4080, 16 GB VRAM, 32 GB RAM. Below that, keep scenes light and run heavy dataset generation in the cloud (Isaac Launchable on Brev).

**This machine is below the GPU minimum (12 GB VRAM vs 16 GB)** — answers Q1 in `docs/ROADMAP.md`:
CPU and RAM are above spec, so keep sensor counts low in E2 and plan to move large F1 dataset runs to the cloud.
The repo venv should pin `usd-core` to the 25.11 line to match Isaac Sim (done in F0.2).

## Two Python environments

| Environment | Used for | How to run |
|-------------|----------|------------|
| Repo venv (Python 3.12) | Pure logic: validator, DES, telemetry adapters, MCP server, tests, CI | `py -3.12 -m venv .venv` → `.venv\Scripts\pip install -e .[dev]` → `pytest` |
| Isaac Sim Python | Anything importing `isaacsim`, `omni`, `carb` | `D:\apps\nvidia\isaac-sim-6.2.0\python.bat -m sim.runner.run ...` |

Rule: modules that import Kit live under `sim/` and `exts/`, import Kit lazily, and keep their core logic in pure functions that the repo venv can test.
Install `usd-core` in the venv at the same major USD version that Isaac Sim ships (check in F0.1).

Repo venv setup (F0.2):

```powershell
py -3.12 -m venv .venv
.venv\Scripts\pip install -e ".[dev]"     # pytest, ruff, usd-core 25.11 (= USD in Isaac Sim)
.venv\Scripts\ruff check .
.venv\Scripts\pytest
```

## Data paths

Read from `.env` (copy `.env.example`) by `pipeline/config.py`, which works in both environments
(no third-party dependencies). Process environment variables override `.env`.
`load_settings()` fails on missing keys or bad values; directories are checked only where needed:
`get_settings().require("usd_root")`.

Scenes reference assets by search path (`@simready/<name>.usd@`);
`PXR_AR_DEFAULT_SEARCH_PATH` points at the asset roots.

## Live Isaac Sim session (python_server)

For interactive work (inspect a stage, run a snippet, take a viewport screenshot) without restarting
Isaac Sim, launch it with the code-editor socket server and send Python to it:

```powershell
D:\apps\nvidia\isaac-sim-6.2.0\isaac-sim.bat --no-window `
  --enable isaacsim.code_editor.python_server `
  --/exts/isaacsim.code_editor.python_server/port=8626 `
  --/exts/omni.services.transport.server.http/port=8611 `
  --/exts/omni.services.transport.server.http/host=127.0.0.1
# wait for "app ready", then:
$send = "D:\apps\nvidia\isaac-sim-6.2.0\skills\isaac-sim-remote\scripts\isaacsim_send.py"
.venv\Scripts\python $send --port 8626 --file D:\apps\nvidia\isaac-sim-6.2.0\skills\isaac-sim-remote\scripts\health_check.py
.venv\Scripts\python $send --port 8626 "import omni.usd; print(omni.usd.get_context().get_stage())"
```

The default ports do not work on this machine: Windows (Hyper-V / WinNAT) reserves TCP 7932–8231,
which covers the HTTP service port (8011) and the python_server port (8226); Kit exits with
`PermissionError` at startup. Check reserved ranges with
`netsh interface ipv4 show excludedportrange protocol=tcp`. Both servers bind to 127.0.0.1 only.
The server executes arbitrary Python, so never expose it beyond localhost.

The same applies to standalone scripts: any extension that pulls in the HTTP service (for
example `omni.kit.converter.cad` in A1) makes Kit exit with code 1. Repo scripts therefore start
`SimulationApp` through `sim.runner.kit.app_config`, which moves the service to `KIT_HTTP_PORT`
(`.env`, default 8611) on 127.0.0.1.

Verified 2026-12-18: health check OK (Isaac Sim 6.2.0, 497 extensions), app ready in ~20 s.

## ROS 2 (from v0.2)

Isaac Sim 6.x on Windows uses native ROS 2 Jazzy installed via Pixi; the WSL2 route is deprecated.
Follow the Isaac Sim 6.2 "ROS 2 installation" page for the Pixi steps (Pixi ≥ 0.68, MSVC Build Tools 2022).

## External services (from v0.3)

- MQTT: Mosquitto on `localhost:1883`
- OPC UA: `asyncua` simulator on `opc.tcp://localhost:4840`
