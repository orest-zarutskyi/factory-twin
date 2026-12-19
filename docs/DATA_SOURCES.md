# Data sources and licenses

No external asset is used before it has a row here. Licenses were checked on the official source
pages on 2026-12-18. Third-party files stay outside git (see `.gitignore`); if a derived file
(e.g. a generated `.urdf`) is ever committed, its upstream license text goes with it.

## In use / selected

| Asset | Used in | Source URL | License | Stored at | Notes |
|-------|---------|------------|---------|-----------|-------|
| UR10e description (xacro → URDF, DAE/STL meshes) | D2, I1–I2 | https://github.com/UniversalRobots/Universal_Robots_ROS2_Description, branch `jazzy`, tag `3.6.1` (commit `3852128`) | BSD-3-Clause (repo `LICENSE`; `meshes/ur10e` has no separate license) | `USD_ROOT/cad_raw/ur_description`, USD in `USD_ROOT/converted/ur10e` | Same version as RoboStack `ros-jazzy-ur-description` 3.6.1 (win-64). Do **not** use UR8LONG/UR15/UR18/UR20/UR30/g-series/Smart Panel meshes: they are under UR's "Graphical Documentation" terms. UR sells this arm as UR12e since May 2025 (same meshes). Downloaded 2026-12-18 (sparse: `urdf/`, `config/ur10e/`, `meshes/ur10e/`, 14 MB); the kinematics-only fixture `tests/fixtures/ur10e_kinematics.urdf` is derived from it. No UR endorsement implied. |
| Robotiq 2F-140 description (xacro → URDF, meshes) | D2 | https://github.com/robotiq/robotiq-ros, tag `v1.4.1` (commit `2aa9724`), `grippers/robotiq_description` | BSD-3-Clause (© Robotiq; `grippers/` © PickNik Robotics) | `USD_ROOT/cad_raw/robotiq_description` | Official Robotiq ROS 2 repo. UR10e + 2F-140 is the pairing used in the Isaac Sim 6.2 manipulator tutorial. |
| Real evaluation images: SDNET 2025, defective bolts and nuts | F0, F2 | https://data.mendeley.com/datasets/cxnj6cp4rb/1 (DOI 10.17632/cxnj6cp4rb.1, Jafari & Dorafshan, 2025) | CC BY 4.0 | `DATASETS_ROOT/real_eval/sdnet2025` | Real photos of bolted steel connections; classes fixed / loosened / missing / corroded; boxes + polygons (Make Sense; CSV and JSON annotation files). One `Dataset.zip`, 3.04 GB (2.83 GiB), v1 of 2025-04-10; 826+ original photos, augmented to 1 500 (Samsung Note 8, 0.3–2 m). Not downloaded yet. Use only original images in the held-out test set, never the augmented copies. Credit authors + DOI wherever metrics or sample images are shown. |
| Operator mocap (RaviMo) | D3 | own capture | own | `MEDIA_ROOT/mocap` | |
| Transformer CAD (primary): "Transformador Trifásico", oil-immersed 3-phase distribution transformer (Patrick, 2013, Inventor student project) | A1, A2, B, D1 | https://grabcad.com/library/transformador-trifasico (snapshot 8, downloaded 2026-12-18) | GrabCAD Terms of Use + **written permission from the author for public portfolio display (requested, pending)** | `USD_ROOT/cad_raw/grabcad_transformador_trifasico` (zip + `src/`); USD: `USD_ROOT/converted/transformador_trifasico` | One AP214 STEP of the full assembly (5.7 MB, mm, 95 products, 226 occurrences, 88 solids), IGES, Inventor sources. Modelled about 10× too small (see `pipeline/ingest/README.md`). Until the permission is recorded here (date, scope, where the message is kept), use locally only: publish metrics, but no renders, videos or screenshots. Raw files and USD never go to git. |
| Transformer CAD (secondary, not downloaded): "Dry-type transformer SW14 is editable" (Nie yong, 2026) | A1 (optional) | https://grabcad.com/library/dry-type-transformer-sw14-is-editable-1 | GrabCAD Terms of Use + written permission needed | — | 28 STEP parts + assembly `8211.STEP`; Chinese file names. Same permission rule. |

## Pending decisions

| Asset | Used in | Status |
|-------|---------|--------|
| HDRIs / materials | D1, F1 | Not chosen yet. |

## Candidates considered (not selected)

| Asset | Source | License | Why not (yet) |
|-------|--------|---------|---------------|
| Screw / empty-hole detection, 821 images (Fraunhofer IPA) | https://zenodo.org/records/17173803 | CC BY 4.0 | Backup real set for F0: clean "screw vs missing screw" task on vacuum-cleaner housings, 2.47 GB. |
| T-LESS (30 industrial objects with CAD) | https://bop.felk.cvut.cz/datasets/ | CC BY 4.0 | Best CAD support for sim-to-real, but no defect classes. |
| MVTec LOCO AD / AD / Screws | https://www.mvtec.com/company/research/datasets | CC BY-NC-SA 4.0 | Non-commercial + ShareAlike; anomaly masks, not detector classes. |
| Other GrabCAD transformer STEPs (TMG-400 oil-immersed, TTO-1000) | https://grabcad.com/library/three-phase-oil-immersed-hermetically-sealed-distribution-transformer-tmg-400-1 | GrabCAD Terms of Use only ("non-commercial, internal use") | Same permission requirement as the selected SW14 model; kept as alternatives. |
| Dry-type distribution transformer, 30k-face mesh | https://sketchfab.com/3d-models/64383c677a8d4f2cb789def68588aa58 | CC BY 4.0 | Clean license, but a mesh, not CAD: skips the STEP → USD path of A1. |
| Schneider Trihal 400 kVA simplified STEP | https://www.se.com/uk/en/download/document/MCADPS0000115_3D-CAD | Schneider site terms (no modification/distribution) | Exterior shell only; brand exposure. |
| Isaac Sim UR10e USD | Isaac Sim asset library | NVIDIA Isaac Sim Additional Software and Materials License | Reference/comparison only; D2 must import from URDF. |
