# D · Cobot Cell — cobot, human operator, safety

Cell scene, cobot imported from URDF, operator animated from RaviMo mocap, speed-and-separation monitoring.

Roadmap: D1 Cell scene · D2 Cobot from URDF · D3 Operator from mocap + safety

## Metrics
| Metric | Value |
|--------|-------|
| Cell opens (headless / GUI) | 0.18 s / 0.18 s, 0 unresolved references |
| Joint tracking RMS error, worst joint (position + velocity targets) | 0.33° |
| Joint tracking RMS error, worst joint (position targets only) | 3.5° |
| URDF → USD import | 2.9 s |
| Min operator–cobot distance | (D3) |
| Safety stops per cycle | (D3) |

RTX 4070 Ti 12 GB, Isaac Sim 6.2.0, physics dt 1/120 s.

## D1 · Cell scene

`scenes/cell.usda` holds only stage metadata (Z-up, metres, kilograms) and three sublayers,
strongest first:

| Layer | Content |
|-------|---------|
| `cell/assets.usda` | transformer (variant set `model`: `cad` = `@simready/transformador_trifasico.usd@` from B2, default; `placeholder` = `@./transformer_placeholder.usda@`) and the UR10e `@converted/ur10e/ur10e/ur10e.usda@` |
| `cell/lighting.usda` | dome light + two rect lights over the assembly area and the workstation |
| `cell/layout.usda` | `/World`, physics scene, 8 × 6 m floor, aisle marking, workstation (top at 0.9 m), cobot pedestal (top at 0.9 m), zones |

`scenes/cell_public.usda` is the same cell with the `placeholder` transformer, for public
renders (see `sim/release/README.md`).

Zones are guide-purpose cubes under `/World/Zones` with `custom string twin:zoneKind`
(`floor` / `workstation`). They do not render, but `cell.zones()` reads them as rectangles
(top of the box = zone height). E1 measures camera coverage of them.

| Zone | Kind | Size (m) | Area (m²) | Height (m) |
|------|------|----------|----------:|-----------:|
| Assembly | floor | 2.8 × 2.2 | 6.16 | 0 |
| Aisle | floor | 8.0 × 1.0 | 8.00 | 0 |
| Workstation | workstation | 1.6 × 0.8 | 1.28 | 0.9 |

**No absolute paths in scenes.** Asset paths are search-path relative (`simready/…`,
`converted/…`); `tests/test_cell_scene.py` fails on any other form. The search path comes
from `PXR_AR_DEFAULT_SEARCH_PATH` in `.env` (`D:\root\library\usd`).

**Finding: Kit's resolver ignores `PXR_AR_DEFAULT_SEARCH_PATH`.** Isaac Sim uses
`OmniUsdResolver`, not USD's default resolver. With the variable set and nothing else, the
transformer reference stays unresolved (0 meshes). Search paths have to be registered with
`omni.client.add_default_search_path(path)`; then all references resolve. `open_cell.py`
does that (`--resolver env` reproduces the failure); usd-core in the repo venv uses
`Ar.DefaultResolver.SetDefaultSearchPath`.

```powershell
# headless (the J1 runner does the same with --task open)
D:\apps\nvidia\isaac-sim-6.2.0\python.bat -m sim.cobot_cell.open_cell --capture
# GUI
D:\apps\nvidia\isaac-sim-6.2.0\python.bat -m sim.cobot_cell.open_cell --gui --capture
# the full Isaac Sim app with the search path from .env
D:\apps\nvidia\isaac-sim-6.2.0\isaac-sim.bat --exec "D:\root\projects\ml\factory-twin\sim\cobot_cell\kit_search_path.py"
```

| Metric | Headless | GUI |
|--------|---------:|----:|
| Open stage (s) | 0.18 | 0.18 |
| Prims / meshes | 1767 / 284 | — |
| Unresolved references | 0 | 0 |
| Frame time p50 / p95 (ms) | 3.6 / 4.4 | 5.7 / — |

GUI numbers are from the run before the cobot was added (250 meshes).
The transformer sits on the floor (min z ≈ 0) inside the Assembly zone (checked in the
venv by `test_transformer_resolves_and_stands_on_floor`, skipped when the asset is not on disk).

Files: `paths.py` (no pxr, safe before `SimulationApp`), `cell.py` (pure pxr: zones,
unresolved references, bounds), `open_cell.py` (Kit), `kit_search_path.py` (Kit startup script).

## D2 · Cobot from URDF

**Source.** UR10e from Universal Robots' `Universal_Robots_ROS2_Description` 3.6.1
(BSD-3-Clause, see `docs/DATA_SOURCES.md`), sparse clone in `USD_ROOT/cad_raw/ur_description`.

**1. xacro → URDF without ROS.** `xacro` (PyPI) resolves `$(find ur_description)` through
`ament_index_python`, which exists only in a ROS 2 install. `xacro_urdf.py` puts a stand-in
module in `sys.modules` that maps package names to folders:

```powershell
python -m sim.cobot_cell.xacro_urdf D:\root\library\usd\cad_raw\ur_description\urdf\ur.urdf.xacro `
    --package ur_description=D:\root\library\usd\cad_raw\ur_description `
    --arg ur_type=ur10e --arg name=ur10e -o D:\root\library\usd\converted\ur10e\ur10e.urdf
```

Result: 13 links, 6 revolute + 6 fixed joints, 14 `package://` meshes, no `ros2_control` block.

**2. URDF → USD.** `import_cobot.py` runs `isaacsim.asset.importer.urdf` 3.11
(`URDFImporter(URDFImporterConfig(...)).import_urdf()`): fixed base, convex-hull colliders,
force drives with position targets, `package://` resolved via `ros_package_paths`.
Import takes 2.9 s.

```powershell
D:\apps\nvidia\isaac-sim-6.2.0\python.bat -m sim.cobot_cell.import_cobot
```

Things to know about the output:
- It has a `Physics` variant set (`none`, `physx`, `mujoco`, `physics`) and **`none` is
  selected by default**: the robot has no joints or drives until `physx` is selected. The cell
  selects it on the reference (`variants = { string Physics = "physx" }`).
- USD angular drive stiffness is per **degree**: the 10⁴ Nm/rad override is stored as 174.5.
- Masses come from the URDF (base 4 kg … wrist 3 0.615 kg); 7 convex-hull colliders.

**3. Drives.** Gains are set at import with regex overrides (`import_cobot.DRIVES`):

| Joints | Stiffness (Nm/rad) | Damping (Nm·s/rad) | Max force (Nm) |
|--------|-------------------:|-------------------:|---------------:|
| shoulder pan, shoulder lift, elbow | 10 000 | 1 000 | 330 / 330 / 150 |
| wrists 1–3 | 2 000 | 200 | 54 |

**4. Trajectory.** The task (`pick_place.py`): from home, above the workstation, down to
pick height, up, carry, above the transformer, back. Tool targets are world points; joint
values come from `kinematics.py`, a pure-Python URDF FK and a tool-down IK (closed-form base
angle, Newton on shoulder and elbow, wrist keeps the tool vertical). The base joint turns
±360°, so each solution takes the base angle nearest the previous waypoint, and home sits
between the table and the transformer: no long swings.

Segments are quintic (zero velocity and acceleration at each waypoint). Each segment is as
short as the limits allow: peak velocity 15/8·Δq/T ≤ 0.7 × URDF velocity limit, peak
acceleration 10/√3·Δq/T² ≤ 0.7² × assumed acceleration limit (UR does not publish one;
8 rad/s² arm, 12 rad/s² wrists). Total: 11.0 s, 7 segments.

**5. Run and measure.** `cobot_trajectory.py` opens the cell, wraps the robot with
`isaacsim.core.experimental.prims.Articulation`, and every physics step (1/120 s) sets the
targets, steps PhysX (`SimulationManager.step`) and reads `get_dof_positions`. It runs the
trajectory twice:
- `position`: position targets only;
- `feedforward`: position and velocity targets (`set_dof_velocity_targets`).

It also checks the import: the world position of `wrist_3_link` from PhysX against FK from
the URDF, every 0.25 s.

```powershell
D:\apps\nvidia\isaac-sim-6.2.0\python.bat -m sim.cobot_cell.cobot_trajectory --clip
```

Joint tracking error, measured − commanded, 1319 steps (run `20261218-232511`):

| Joint | RMS, position (°) | Max, position (°) | RMS, feedforward (°) | Max, feedforward (°) |
|-------|------------------:|------------------:|---------------------:|---------------------:|
| shoulder_pan_joint | 3.535 | 7.966 | 0.023 | 0.050 |
| shoulder_lift_joint | 3.332 | 7.921 | 0.328 | 0.533 |
| elbow_joint | 2.399 | 7.700 | 0.224 | 0.319 |
| wrist_1_joint | 2.388 | 5.083 | 0.097 | 0.196 |
| wrist_2_joint | 0.002 | 0.006 | 0.002 | 0.007 |
| wrist_3_joint | 0.000 | 0.000 | 0.000 | 0.000 |

| Check | Position | Feedforward |
|-------|---------:|------------:|
| Worst RMS (°) | 3.54 | 0.33 |
| USD vs URDF FK, `wrist_3_link`, max (mm) | 0.53 | 0.47 |
| Physics step p50 / p95 (ms) | 4.7 / 5.6 | 5.5 / 6.6 |

Why position-only lags 10×: the PhysX drive torque is `K·(q* − q) + D·(q̇* − q̇)`. With
position targets only, `q̇* = 0`, so the damping term brakes the joint whenever it moves and
the error grows with speed (peaks are mid-segment, at peak velocity). Sending the planned
velocity as `q̇*` turns that term into a feed-forward. The remaining error on shoulder lift and
elbow is gravity: there is no gravity compensation, so it sags by about τ_g/K. Wrist 2 and 3
barely move in this task (the tool stays vertical).

The FK check (< 0.6 mm) says the imported USD has the URDF's kinematics; the residual is the
tracking error itself (FK uses the measured joint values, PhysX reports the link pose after
the step).

**Clip.** `--clip` renders a fixed camera through a Replicator render product and `rgb`
annotator (`rep.orchestrator.step(delta_time=0)`, so rendering does not move the timeline),
30 fps, 1280 × 720, encoded with ffmpeg: 330 frames, 11 s. Kept local
(`MEDIA_ROOT/runs/cobot_trajectory/<ts>/cobot_trajectory.mp4`): the transformer may not be
shown publicly until the author's permission is recorded in `docs/DATA_SOURCES.md`.

Files: `xacro_urdf.py`, `import_cobot.py` (Kit), `kinematics.py`, `trajectory.py`,
`pick_place.py` (pure), `cobot_trajectory.py` (Kit). Tests: `tests/test_cobot.py` on
`tests/fixtures/ur10e_kinematics.urdf` (the UR10e joint chain, meshes and inertia removed).
