# B · SimReady — asset validation and fixing

Validator (pure `pxr`, no Kit) and fixer that make assets simulation-ready: units, collisions, mass, semantics, materials.
Rule IDs follow NVIDIA SimReady Foundation where a rule matches.

Roadmap: B1 Validator core · B2 Fixer · B3 Compare with official `simready-validate`

## Run
`python -m pipeline.simready.validate <asset.usd> --json report.json [--fix]` (B1/B2)

## Rules
| ID | Group | Check | Fixture |
|----|-------|-------|---------|

## Comparison with simready-validate (B3)
| Asset | Ours | Official | Notes |
|-------|------|----------|-------|
