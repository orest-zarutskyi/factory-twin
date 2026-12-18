# B · SimReady — asset validation and fixing

Validator (pure `pxr`, no Kit) and fixer that make assets simulation-ready: units, collisions, mass, semantics, materials.
Rule IDs follow NVIDIA SimReady Foundation where a rule matches.

Roadmap: B1 Validator core · B2 Fixer · B3 Compare with NVIDIA's SimReady validator

## Code

| File | What it does |
|---|---|
| `rules.py` | Rule registry (`@rule(id, group, severity, title)`), a shared `Context` (prims with instance proxies, unique prims per prototype, render gprims, rigid bodies, colliders, asset paths) and the checks |
| `validate.py` | `validate(path, rule_ids)` → JSON-ready report; CLI with a text summary and exit code; `--fix` runs validate → fix → validate |
| `fix.py` | Fixer: TOML profile loader, part classification by name, colliders, rigid body, mass from density × volume, labels, physics materials, fallback render materials |
| `profiles/transformador_trifasico.toml` | Profile for the transformer: 7 materials, 15 name rules |
| `sim/simready/physx_check.py` | Isaac Sim check of a fixed asset: PhysX height map over the labelled parts, steel pucks dropped on flat spots |
| `compare.py` | B3: resolves an official SimReady profile to requirement codes from the tier files; compares both validators per fixture and per asset; Markdown tables |
| `sim/simready/official_validate.py` | B3: runs NVIDIA's validator (profile requirements + those sharing an ID with ours) and ours on the same files inside Kit; writes one JSON |
| `tests/fixtures/simready/build.py` | Builds `good.usda` and one broken copy per rule (`<ID>.usda`, dots → `_`); `profile.toml` is the fixtures' fix profile |

## Run

```
python -m pipeline.simready.validate <asset.usd> --json report.json [--rules UN.001,VG.002]
python -m pipeline.simready.validate --list          # rules as a Markdown table
python -m tests.fixtures.simready.build              # regenerate the fixtures

# B2: fix into a new file (the source is never touched), print the before/after diff
python -m pipeline.simready.validate <asset.usd> --fix <profile.toml> [--out fixed.usd] [--json r.json]

# B2: PhysX check in Isaac Sim (python.bat, repo root on PYTHONPATH)
<ISAAC_SIM_ROOT>\python.bat -m sim.simready.physx_check <fixed.usd> [--label lid]

# B3: both validators on the fixtures and assets (Kit), then the tables again from the JSON (venv)
<ISAAC_SIM_ROOT>\python.bat -m sim.simready.official_validate --fixtures tests/fixtures/simready <asset.usd> ... [--profile Prop-Robotics-Physx] [--version 2.1.0]
python -m pipeline.simready.compare <run>/official_validate.json [--md comparison.md]
```

Exit code 0 when no rule reports an error (warnings are allowed), 1 otherwise, 2 for usage errors.
CI runs every rule test and validates `good.usda`.

## Rules

IDs come from NVIDIA's requirement catalog that ships with Isaac Sim 6.2
(`extscache/omni.asset_validator.core-1.22.0/pip_prebundle/usd_validation_nvidia/capabilities/capabilities.json`,
prefix `com.nvidia.usd.` dropped). Severity follows its wording: "must" is an error, "should" is a warning.
`FT.` marks a rule of ours with no NVIDIA counterpart.

| ID | Group | Severity | Check | Fixture defect |
|----|-------|----------|-------|----------------|
| UN.001 | stage | error | `upAxis` is authored | `upAxis` cleared |
| UN.006 | stage | error | `upAxis` is Z | Y-up |
| UN.002 | stage | error | `metersPerUnit` is authored | `metersPerUnit` cleared |
| UN.007 | stage | error | `metersPerUnit` = 1.0 | 0.01 (cm) |
| UN.003 | stage | error | `kilogramsPerUnit` authored when physics schemas are present | `kilogramsPerUnit` cleared |
| HI.004 | stage | error | `defaultPrim` is authored and exists | `defaultPrim` cleared |
| HI.001 | stage | error | One root prim (class prims not counted) | extra root `/Extra` |
| HI.003 | stage | error | Default prim is Xformable | root is a `Scope` |
| VG.002 | geometry | warning | Point-based prims author `extent`; every extent matches its computed bounds | stale extent (half size) |
| VG.014 | geometry | error | Face counts ≥ 3, counts sum = indices, indices in range | index 99 of 8 points |
| VG.019 | geometry | warning | No zero-area faces (Newell area ≤ 1e-12 × bbox diagonal², unit-free) | extra triangle `[0, 0, 1]` |
| VG.028 | geometry | error | Normals: count matches interpolation, no NaN, no zero length | one zero normal |
| RB.COL.001 | physics | error | The asset has colliders; every rigid body has one on itself or below | `CollisionAPI` removed |
| RB.007 | physics | warning | Every rigid body (or one of its colliders) has `MassAPI` with mass or density > 0 | `MassAPI` removed |
| RB.003 | physics | error | `RigidBodyAPI` only on Xformable prims | body is a `Scope` |
| RB.005 | physics | error | No `RigidBodyAPI` inside an instance (on an instance proxy) | rigid body inside the bolt prototype |
| SL.001 | semantics | error | Every rendered gprim has a label (`SemanticsLabelsAPI`, own or inherited) | root label removed |
| SL.003 | semantics | error | No legacy `SemanticsAPI` schemas or `semantic:*` attributes | legacy `SemanticsAPI:Semantics` on the body |
| SL.NV.002 | semantics | error | Label attributes have no time samples | label also authored at t = 1 |
| FT.MAT.001 | materials | error | Every rendered gprim resolves a bound material, or (for a mesh) its `materialBind` GeomSubsets with materials cover every face | binding removed |
| AA.001 | paths | error | No absolute asset paths (drive, leading slash, `file:`) in sublayers, references, payloads, asset attributes. Stricter than NVIDIA's "anchored paths": search paths like `@simready/x.usd@` are allowed, scenes use them | texture `@D:/textures/steel.png@` |
| AA.003 | paths | warning | Asset paths use forward slashes | texture `@./textures\steel.png@` |

Design choices:
- **Instancing.** Data checks (geometry, legacy semantics) run once per prototype prim, not once per instance. Checks that depend on ancestors (labels, material bindings) run on every drawn prim, instance proxies included.
- **Purpose.** Only `default`/`render` gprims need labels and materials; collision proxies with `purpose = guide` don't.
- **Static props.** A prop with no rigid body still needs colliders (`RB.COL.001`), as in NVIDIA's `RB.COL.002`: static assets carry colliders only.
- Not covered yet (candidates): VG.027 (normals present), VG.025 (asset at origin), HI.006, RB.006 (nested bodies), JT.* (joints), NVM.* (non-visual materials).

Each fixture trips its own rule and no other (`tests/test_simready_validate.py`). A test also rebuilds the fixtures and compares them with the committed files.

## Results (B1)

`python -m pipeline.simready.validate` on the transformer from A1/A2 (2.8 s, 1541 drawn prims, 266k triangles).

| Asset | Failed rules | Errors | Warnings |
|---|---|---|---|
| `transformador_trifasico.usd` (A1, raw HOOPS) | UN.007, RB.COL.001, SL.001 | 252 | 0 |
| `transformador_trifasico_opt.usd` (A2) | RB.COL.001, SL.001 | 251 | 0 |

- UN.007 passes after A2 (mm → m).
- **RB.COL.001** — the converter writes no physics. B2 adds colliders.
- **SL.001** — 250 of 250 drawn meshes have no label. B2 adds labels from a name map.
- Geometry, units after A2, hierarchy, materials and paths all pass. That includes 0 zero-area faces in 80 unique meshes.
- **A false positive, fixed in B2.** The first FT.MAT.001 flagged 3 multi-colour meshes (tank, nameplate, lid). They have no mesh-level binding, but HOOPS splits them into per-colour `GeomSubset`s, each with its own material, covering every face (e.g. the nameplate: 72 + 49 + 450 + 2332 = 2903 faces). The rule now accepts full subset coverage and reports uncovered faces.

Reports: `USD_ROOT/converted/transformador_trifasico/simready_report.json` and `simready_report_opt.json`.

## Fixer (B2)

`--fix PROFILE` copies the asset to a new file, fixes it there and validates it again. Only what is missing is added; existing data is kept. It does not touch units (that is A2's `optimize`), geometry or paths: those need a person's decision.

| Step | What it authors | Rule |
|---|---|---|
| Colliders | `CollisionAPI` + `MeshCollisionAPI` on rendered meshes: `convexDecomposition` under a rigid body (dynamic parts), `none` (triangle mesh) for a static asset | RB.COL.001 |
| Rigid body | `RigidBodyAPI` on the default prim when the profile says `body = "dynamic"` and there is none | — |
| Units | `kilogramsPerUnit = 1` once physics is present | UN.003 |
| Labels | `SemanticsLabelsAPI:class` from the profile's name map, on the matched part | SL.001 |
| Physics materials | `PhysicsMaterials/<name>` (`PhysicsMaterialAPI`: density, friction, restitution) bound with purpose `physics`, `strongerThanDescendants` | — |
| Mass | `MassAPI.mass` on rigid bodies without one: Σ density × mesh volume below the body | RB.007 |
| Render material | `UsdPreviewSurface` from `displayColor` for gprims with none | FT.MAT.001 |

How it works:
- **Profile (TOML).** It sets the body type (`static` / `dynamic`), a density and friction table, and name rules (`match` regex → `label`, `material`). For each drawn mesh the nearest ancestor-or-self whose name matches wins; on one name the first rule wins, so fastener standards (DIN 933, ISO 4032, …) come before part words (`isolador`, `tampa`). Unmatched meshes get the default label and material.
- **Instancing.** A collider is per geometry, so it goes on the source mesh under `/Prototypes` (the instance's internal-reference target): one edit covers every instance. A label or physics material is per part, so it goes on the nearest prim outside the instance (usually the instance prim itself). Editing a prototype recomposes the stage and expires instance-proxy handles: the fixer keys its data by path, resolves sources before authoring, and starts each pass from a fresh traversal.
- **Physics-purpose lookup.** `ComputeBoundMaterial("physics")` falls back to all-purpose (render) bindings, which carry no `PhysicsMaterialAPI` and which PhysX ignores. Without care, a mesh looks covered when it is not: the first version bound physics materials to 3 prims instead of 247. The fixer checks for `PhysicsMaterialAPI` on the resolved material, and binds with `strongerThanDescendants` so the part's physics material wins over the render bindings on its meshes.
- **Mass.** Signed volume by the divergence theorem over each mesh, × |det| of its world transform, × density. Unwelded CAD tessellation is fine as long as the surface is closed.

### Results (B2)

`transformador_trifasico_opt.usd` → `USD_ROOT/simready/transformador_trifasico.usd`, so scenes can reference it as `@simready/transformador_trifasico.usd@` (D1).

| | Before | After |
|---|---|---|
| Rules failed | RB.COL.001, SL.001 (251 errors) | none (0 errors, 0 warnings) |
| Colliders | 0 | 80 source meshes → 250 drawn, triangle mesh (static) |
| Labelled parts | 0 | 247 prims in 15 classes, 0 conflicts |
| Physics materials | 0 | 7 materials on 247 prims; 250/250 meshes resolve one |
| Estimated mass | — | 2223 kg: steel 1212, copper 888, porcelain 73, brass 39, wood 7, rubber 3.5, aluminium 0.5 |
| Fix time | — | 2.4 s for the fix alone (2.3 s of it: volumes of 80 meshes, pure Python), plus one validation before and one after (2.8 s each on an idle machine) |

Labels: bolt 54, washer 50, nut 42, coil 41, transformer_part 13 (unmatched names such as `peaalfa`, `trifasico_bifasico`), tap_changer 12, base_bracket 8, clamp 8, wood_block 8, bushing 3, gasket 2, ground_connector 2, lid 2, nameplate 1, tank 1.

The mass estimate is plausible for a 1.6 m oil-free three-phase distribution transformer (typically 1–2.5 t). The coils count as solid copper, so their share is an upper bound.

**PhysX check** (`sim/simready/physx_check.py`, Isaac Sim 6.2, PhysX, dt = 1/120 s, 4 s simulated):

| Metric | Value |
|---|---|
| Asset reference + load | 0.37 s |
| PhysX parse (`initialize_physics`) | 0.20 s |
| Physics step, 250 triangle-mesh shapes + 3 pucks | p50 0.93 ms, mean 2.5 ms, p95 9.3 ms |
| Height map over the lid ± 0.4 m (1 cm grid) | 26 989 rays in 0.35 s |
| Collider / physics material under each drop point | `tampa1` (lid) / `PhysicsMaterials/steel` |
| 3 steel pucks (Ø 8 cm × 3 cm) dropped from 5 cm | all rest on the lid: gap 0.00–0.01 mm, drift 1.8–3.2 mm, still for the last 0.5 s |

Two pitfalls on the way, both in the test rather than the asset:
- A 1 cm puck falling 0.8 m at dt = 1/60 s moves 3 cm per step and tunnelled through the lid's triangle mesh. Fixed with a 3 cm puck, a 5 cm drop and dt = 1/120 s.
- Points picked as fractions of the lid's bounding box landed next to the bushings, and the pucks sat on the fasteners there. The drop points now come from the height map: flat spots (≤ 2 mm range over 1.5 × the puck radius) that lie on the labelled parts, spread out by farthest-point sampling.

Reports: `USD_ROOT/simready/transformador_trifasico_fix_report.json` (before, fix summary, after), `MEDIA_ROOT/runs/physx_check/20261218-114939/metrics.json`.

## Comparison with the official validator (B3)

**What runs.** Isaac Sim 6.2 ships NVIDIA's SimReady rules in the `isaacsim.asset.validation` extension: two wheels, `simready-foundation-tier-core` and `-tier-isaac` (0.0.1a6). They run on the `usd_validation_nvidia` engine (1.22.0, from `omni.asset_validator.core`). Each tier holds profiles (TOML: profile → version → features) and features (JSON: feature → requirement codes). The loader that registers them is not shipped, so the CLI rejects `--profile Prop-Robotics-Physx` (the list of valid profiles is empty). `compare.resolve_profile` reads the tier files instead. `official_validate` enables the resulting requirements on a `ValidationEngine` (codes are namespaced: `com.nvidia.simready.UN.006`, else `com.nvidia.usd.*`) and runs both validators on the same files in one Kit process.

**Profile.** `Prop-Robotics-Physx` 2.1.0 (latest; the roadmap's "Robotics-Prop"): 6 features, 43 requirements, all with a registered checker. Added to them: 9 official requirements that are not in the profile but share an ID with one of ours (UN.001, UN.002, UN.003, VG.019, RB.COL.001, SL.001, SL.003, SL.NV.002, AA.003). Total 52.

### Fixtures: does each validator catch the defect?

Each broken fixture breaks one of our rules. A validator "catches" it when it reports that rule's ID on the fixture and not on `good.usda`.

| Fixture (rule broken) | Ours | Official | In profile | Verdict | Official also flags |
|---|---|---|---|---|---|
| AA.001 | yes | yes | yes | agree | NP.008 |
| AA.003 | yes | yes | no | agree | AA.001, NP.008 |
| FT.MAT.001 | yes | - | no | no official rule | VM.MAT.001 |
| HI.001 | yes | yes | yes | agree | - |
| HI.003 | yes | yes | yes | agree | - |
| HI.004 | yes | yes | yes | agree | HI.003 |
| RB.003 | yes | yes | yes | agree | - |
| RB.005 | yes | yes | yes | agree | - |
| RB.007 | yes | yes | yes | agree | - |
| RB.COL.001 | yes | no | no | ours only | - |
| SL.001 | yes | on good too | no | official flags good too | - |
| SL.003 | yes | no | no | ours only | - |
| SL.NV.002 | yes | no | no | ours only | - |
| UN.001 | yes | yes | no | agree | UN.006 |
| UN.002 | yes | yes | no | agree | UN.007 |
| UN.003 | yes | no | no | ours only | - |
| UN.006 | yes | yes | yes | agree | - |
| UN.007 | yes | yes | yes | agree | - |
| VG.002 | yes | no | yes | ours only | - |
| VG.014 | yes | yes | yes | agree | - |
| VG.019 | yes | yes | no | agree | - |
| VG.028 | yes | yes | yes | agree | - |

Agree 15 of 22. FT.MAT.001 is our own ID, but the official VM.MAT.001 catches the same fixture, so in substance 16.

**Why the other six differ** (read from the official checkers' source):

| Rule | Official behaviour | Ours |
|---|---|---|
| UN.003 | Never fires. It tests `UsdPhysics.GetStageKilogramsPerUnit(stage) is None`, but that call returns the fallback 1.0 when nothing is authored (checked on the fixture). `StageHasAuthoredKilogramsPerUnit` is the test that works. | Flags physics without authored `kilogramsPerUnit` |
| VG.002 | Checks that `extent` exists (and has as many time samples as `points`), not that it matches the points | Compares `extent` with the bounds of `points` |
| RB.COL.001 | Same text, "Colliding Gprims must apply the Collision API", read the other way: flags `CollisionAPI` on a prim that is not a Gprim | Flags an asset, or a rigid body, with no collider at all |
| SL.001, SL.003, SL.NV.002 | Reads only the `SemanticsLabelsAPI` instance `wikidata_qcode`, values `Q` + digits (Wikidata items). Our fixtures label in `class`, so SL.001 already fails on `good`, and the SL.003 / SL.NV.002 fixtures (which break the `class` labels) look the same as `good` | Reads the `class` taxonomy, the one Replicator writes into annotator output (module F) |

**What the official validator checks and we don't.** These fire on `good.usda`:

| Code | Requirement | Cost to add |
|---|---|---|
| NP.005 | The asset file sits in `<asset>/<…>/<asset>.usd` (folder named after the asset) | packaging |
| NP.006 | SimReady metadata in `customLayerData["simready_metadata"]` or a sidecar JSON | small |
| GSP.001 | At least one grasp-vector prim | a prop for grasping |
| PMT.001 | Every collider has a `material:binding:physics` | small; the B2 fixer already binds them |
| SL.001 (QCode) | `wikidata_qcode` labels | small in the fixer, plus looking up Q-codes |

On the 23 fixtures there is also one official crash. `NormalsWindingsChecker` (VG.029) raises `Index out of range` on `VG_014.usda`, the mesh with a face index past the end of `points`. The engine reports it as severity ERROR, not as a finding. The official VG.014 does catch the defect itself.

### Transformer

Issue count per code, ours / official. Every code either validator reported is listed.

| Code | A1 raw HOOPS | A2 `_opt` | B2 fixed |
|---|---|---|---|
| UN.007 | 1 / 1 | 0 / 0 | 0 / 0 |
| RB.COL.001 | 1 / 0 | 1 / 0 | 0 / 0 |
| SL.001 | 250 / 250 | 250 / 250 | 0 / 250 |
| RB.001 (rigid bodies exist) | - / 1 | - / 1 | - / 1 |
| NP.005, NP.006, GSP.001 | - / 3 | - / 3 | - / 3 |
| **Total** | **252 / 255** | **251 / 254** | **0 / 254** |

- Both see the same 250 unlabelled meshes before the fix. After the fix, ours passes and the official SL.001 still fails on all 250: the B2 labels are `class`, not `wikidata_qcode`.
- RB.001 fails on all three versions. The profile is for props (dynamic, graspable objects); a 2.2 t transformer is static equipment, so `Prop-Robotics-*` is the wrong target for it. None of the 9 profiles in the tiers is for static equipment: `Prop-Robotics-{Neutral,Physx,Isaac}`, `Robot-Body-{Neutral,Isaac,Runnable}`, `Package{,-NoBOM,-Candidate}`.
- PMT.001 passes after B2: all 250 colliders resolve a physics material. That confirms the B2 binding fix (`strongerThanDescendants`) from the official side.

**Speed.** Same files, same Kit process, same USD build:

| | Ours | Official |
|---|---|---|
| Transformer (250 meshes, 80 unique) | 3.4–3.5 s | 11.5–11.9 s |
| 23 fixtures | 0.16 s | 1.09 s |

The official engine runs with its defaults (`variants=True`, `instance_prototypes=True`: every variant set and every instance prototype is validated as well); the cause of the gap was not profiled. The whole run took 60 s: 46.6 s of validation, the rest Kit start-up and loading the extension.

### Takeaways

- 21 of our 22 rules have an official requirement with the same ID. They agree on 15. The other 6: an official bug (UN.003), a narrower official check (VG.002), the same text read the other way (RB.COL.001), and a different label taxonomy (SL.001, SL.003, SL.NV.002).
- The biggest gap for SimReady compliance is semantics: the official profile wants Wikidata Q-codes (`wikidata_qcode`); the SDG pipeline wants readable classes (`class`). An asset can carry both. That is a fixer change: a `qcode` column in the profile (see Backlog).
- The NP.* packaging rules and GSP.001 matter for publishing a SimReady prop, not for this twin's simulation; they stay out of our validator.

Run: `MEDIA_ROOT/runs/official_validate/20261218-225753/` (`official_validate.json`, `comparison.md`).
