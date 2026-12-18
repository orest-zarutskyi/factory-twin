# E · Camera Coverage — FOV, coverage, LiDAR

Camera placement from config, coverage of floor and workstation zones, RTX LiDAR and synchronized multi-sensor capture.

Roadmap: E1 Coverage v1 · E2 RTX LiDAR + synchronized capture

## Metrics
Covered = seen by at least one camera. At res = seen with ≥ 100 px/m (1 cm per pixel).
Redundant = seen by two or more cameras. Grid 5 cm, cobot in its home pose
(run `20261218-233057`).

| Camera set | Zone | Covered % | At res % | Redundant % | Best px/m, median |
|------------|------|----------:|---------:|------------:|------------------:|
| baseline_2 | Assembly | 98.5 | 84.6 | 33.4 | 118 |
| baseline_2 | Workstation | 100.0 | 86.7 | 83.8 | 122 |
| baseline_2 | Aisle | 83.0 | 35.7 | 64.8 | 86 |
| proposed_4 | Assembly | 99.9 | 95.4 | 90.7 | 154 |
| proposed_4 | Workstation | 100.0 | 100.0 | 100.0 | 348 |
| proposed_4 | Aisle | 100.0 | 55.1 | 75.9 | 131 |

Two cameras see almost the whole assembly area, but only 34 % of it from two sides, and
the far part of the aisle is either unseen (under `cam_ne`, which looks away) or seen at under
1 cm/px. The workstation camera fixes the workstation and doubles the assembly redundancy.
The aisle camera makes the aisle fully visible, but a 90° lens looking along an 8 m aisle
resolves only 55 % of it at 1 cm/px: the far half needs a second aisle camera or a longer lens.

## E1 · Coverage v1

```powershell
D:\apps\nvidia\isaac-sim-6.2.0\python.bat -m sim.camera_coverage.run_coverage --views
# or through the J1 runner
D:\apps\nvidia\isaac-sim-6.2.0\python.bat -m sim.runner.run --task coverage
```

**Config.** `cameras.toml` lists camera sets: position, target (look-at, no roll),
resolution, horizontal FOV, range; shared defaults in `[camera_defaults]`. Grid step, floor
extent and the resolution requirement are in `[grid]`.

**Method** (`coverage.py`, pure; `run_coverage.py`, Kit):
1. Open the cell, start physics (colliders: floor, table top, pedestal, transformer from B2,
   robot links), put the cobot in its home pose.
2. Sample the floor plan on a 5 cm grid (8 × 6 m → 19 200 points). A PhysX raycast straight
   down finds the first surface at each point: floor, table top, transformer, robot. That
   surface point (with its normal) is the sample, so the transformer counts as part of the
   Assembly zone and the table top as the Workstation zone.
3. Zones are the guide-purpose boxes from D1 (`/World/Zones`, `twin:zoneKind`).
4. For each camera and sample: inside the image (pinhole projection) and range, and a raycast
   from the camera to the point that does not stop more than 2 cm before it. Then pixel
   density: `px/m = f_px · cos θ / r` (θ = angle between surface normal and the ray; worst
   direction, so conservative).
5. Per zone: covered, covered at resolution, redundant, median of the best camera's density,
   share seen by each camera. Heatmap PNG per set.

Raycasts instead of depth renders: no render products, no GPU memory, and exact per-point
answers; 93 500 raycasts take 0.75 s (surface) + 0.4–0.8 s per set. Depth renders would cost a
render per camera, but would see visual meshes (the raycasts see only colliders: thin parts
without colliders, such as table legs, do not occlude here).

**Heatmap** (`heatmap_<set>.png`, top-down, +y up, 4 px per 5 cm cell): red = unseen,
orange = seen below 100 px/m, yellow / light green / dark green = seen at resolution by
1 / 2 / 3+ cameras, grey = outside the zones, white = zone outlines, blue dots = cameras.
`--views` also saves what each camera sees (`view_<camera>.png`, Replicator `rgb`
annotator). Both stay local: the transformer may not be shown publicly yet
(`docs/DATA_SOURCES.md`).

| Step | Time |
|------|-----:|
| Open cell | 0.17 s |
| Surface sampling, 19 200 rays | 0.75 s |
| baseline_2, 2 cameras | 0.42 s |
| proposed_4, 4 cameras | 0.76 s |

Files: `cameras.toml`, `coverage.py` (camera model, statistics, heatmap, a small PNG writer so
the venv needs no imaging library), `run_coverage.py` (Kit). Tests: `tests/test_camera_coverage.py`.

Limits of v1: static scene (one robot pose, no operator; D3 adds the operator), colliders
stand in for visible geometry, no lens distortion, no lighting or exposure (a pixel counts as
seen if it is in view).
