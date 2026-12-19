# E · Camera Coverage — FOV, coverage, LiDAR

Camera placement from config, coverage of floor and workstation zones, RTX LiDAR and synchronized multi-sensor capture.

Roadmap: E1 Coverage v1 · E2 RTX LiDAR + synchronized capture (see the E2 section for its metrics)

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

## E2 · RTX lidar + depth, synchronized capture

```powershell
D:\apps\nvidia\isaac-sim-6.2.0\python.bat -m sim.camera_coverage.run_capture [--scene scenes/cell_public.usda]
D:\apps\nvidia\isaac-sim-6.2.0\python.bat -m sim.runner.run --task capture   # same, through the J1 runner
```

One Isaac Sim process, one clock. The timeline plays and every Kit frame (1/60 s) the script
reads two sensors:
- **RGB-D camera**: `cam_ws` from `cameras.toml` at half resolution (960 × 540, 90° HFOV).
  One render product carries the `rgb`, `distance_to_image_plane` and `ReferenceTime`
  annotators.
- **RTX lidar**: the default rotary OmniLidar of Isaac Sim 6.2 (128 channels, 10 Hz,
  ±15° vertical). It is created with `isaacsim.sensors.experimental.rtx.Lidar`, outputs
  Cartesian points in the world frame, and is read through `LidarSensor` and the
  `GenericModelOutput` annotator.

The lidar's ±15° fan, mounted level, misses everything near the floor. It sits on a 2.4 m post
in the south-west corner instead, tilted 25° towards the cell (`multisensor.tilt_quaternion`).

Two checks, both in pure code (`multisensor.py`):
- **Timing.**
  - Each camera frame's reference time is compared with the timeline time.
  - Each lidar scan's start and end times are compared with the time it was read.
  - Each camera frame is paired with the nearest scan.
- **Geometry.**
  - The lidar points are projected into the depth camera, and their depth along the camera
    axis is compared with the depth image.
  - The sensors look from different places, so a point behind the surface the camera sees is
    hidden from the camera ("occluded"): that is not an error.
  - A point well in front of that surface ("conflict") is an error.

### Metrics

Run `run_capture/base` (`cell.usda`, cobot at home, 120 frames = 2 s), RTX 4070 Ti:

| Check | Result |
|-------|-------:|
| Camera frames with reference time = simulation time | 116 / 119 stamped (exact from frame 6 on) |
| Largest camera offset | 1 frame (16.7 ms), during warm-up only |
| Lidar scans, period | 20 scans, 100.0 ms each, 0 ms jitter |
| Points per scan | 78 989 |
| Camera frame → nearest scan | ≤ 50 ms (half a period) for 119 / 119 frames |
| Lidar points in the camera view | 71 039 |
| … agree with the depth image (< 2 cm) | 84.0 % (median error 1.4 mm) |
| … hidden from the camera (occluded) | 15.3 % |
| … in conflict (in front of the depth surface by 2 cm or more) | 0.76 % |
| P95 error of the visible points | 6 mm |
| Floor returns (|z| < 5 cm), median height | 0.0 mm (P95 2.1 mm), 46 926 points |
| Kit frame with both sensors, p50 / p95 | 15.4 / 23.6 ms |

The public scene (`cell_public.usda`, placeholder transformer): 78 864 points/scan, 81.9 %
agree, 1.8 % conflict, 1.4 mm median error.

Reading the numbers:
- **Timing.**
  - Both sensors are stamped from the simulation clock. Once the renderer has settled, every
    camera frame carries exactly its simulation time.
  - Lidar scans end on exact 100 ms boundaries.
  - The first frames after `play` have no reference time, and one frame is stamped a frame
    ahead. Anything that consumes the data (Replicator writers, the I1 ROS 2 bridge) should
    skip the first ~6 frames.
- **Geometry.**
  - The two sensors agree to about a millimetre where both see the same surface.
  - The 0.8 % of conflicting points sit on object edges: a lidar return lands on the edge of
    a part while the pixel it projects to sees the floor behind it.

Output (local, `<MEDIA_ROOT>/runs/sensor_capture/<ts>/`):
- `rgb.png`;
- `depth_mm.png` (16-bit, mm);
- `lidar_last_scan.ply` (world frame);
- `lidar_over_rgb.png` (the lidar points drawn into the camera image, coloured by range);
- `metrics.json`, which also holds the per-frame camera offsets.

Regression: `sim/runner/baselines/capture.json` holds 10 checks: timing, points per scan,
agree/conflict share, median error and floor height.

Files: `multisensor.py` (pure: timing, pairing, projection, tilt, PLY), `run_capture.py`
(Kit). Tests: `tests/test_multisensor.py`.

Limits:
- static scene: the robot holds its home pose, so the lidar's motion distortion over a
  100 ms scan is not tested;
- one lidar model, no noise model;
- the camera has no lens distortion;
- VRAM: one 960 × 540 render product plus the lidar fits the 12 GB card with room to spare.
