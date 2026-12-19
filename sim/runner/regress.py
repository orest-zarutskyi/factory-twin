"""Compare a run's metrics.json with a committed baseline (J1). Pure Python.

    python -m sim.runner.regress <run>/metrics.json [--baseline sim/runner/baselines/<task>.json]
    python -m sim.runner.regress <run>/metrics.json --write-baseline   # accept as the baseline

A baseline is a list of checks on dotted paths into the metrics document:

    {"path": "metrics.sets.baseline_2.zones.Assembly.covered_pct", "value": 98.54, "abs_tol": 0.5}
    {"path": "metrics.modes.feedforward.worst_rms_deg", "value": 0.33, "rel_tol": 0.1}
    {"path": "metrics.unresolved_references", "equals": []}
    {"path": "metrics.open_s", "max": 1.0}

A numeric check passes when |current - value| <= max(abs_tol, rel_tol * |value|).
`--write-baseline` builds the checks from the run with the per-task rules in `RULES`
(path patterns use fnmatch: `*` matches one or more path segments).
Exit code: 0 all checks pass, 1 any check fails or a path is missing, 2 bad input.
"""

from __future__ import annotations

import argparse
import fnmatch
import json
import math
import sys
from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path

from sim.runner.schema import validate

BASELINES = Path(__file__).with_name("baselines")
MISSING = object()

# task -> [(path pattern, check spec without "value")]; the first matching rule wins.
RULES: dict[str, list[tuple[str, dict[str, object]]]] = {
    "open": [
        ("status", {"equals": True}),
        ("metrics.unresolved_references", {"equals": True}),
        ("metrics.prims", {"equals": True}),
        ("metrics.meshes", {"equals": True}),
        ("metrics.open_s", {"max_factor": 5.0, "max_floor": 1.0}),
    ],
    "coverage": [
        ("status", {"equals": True}),
        ("metrics.grid.samples", {"equals": True}),
        ("metrics.sets.*.zones.*.covered_pct", {"abs_tol": 0.5}),
        ("metrics.sets.*.zones.*.covered_at_res_pct", {"abs_tol": 0.5}),
        ("metrics.sets.*.zones.*.redundant_pct", {"abs_tol": 0.5}),
        ("metrics.sets.*.zones.*.best_px_per_m_p50", {"rel_tol": 0.02}),
    ],
    "trajectory": [
        ("status", {"equals": True}),
        ("metrics.duration_s", {"abs_tol": 0.001}),
        ("metrics.modes.*.worst_rms_deg", {"rel_tol": 0.1, "abs_tol": 0.02}),
        ("metrics.modes.*.worst_max_deg", {"rel_tol": 0.1, "abs_tol": 0.05}),
        ("metrics.modes.*.joints.*.rms_deg", {"rel_tol": 0.1, "abs_tol": 0.02}),
        ("metrics.modes.*.fk_check_max_mm", {"max_factor": 2.0, "max_floor": 1.0}),
    ],
    "capture": [
        ("status", {"equals": True}),
        ("metrics.camera_timing.max_offset_frames", {"max_factor": 1.0, "max_floor": 1.0}),
        ("metrics.camera_timing.monotonic_after_settle", {"equals": True}),
        ("metrics.lidar_timing.period_ms_median", {"abs_tol": 0.01}),
        ("metrics.lidar_timing.points_median", {"rel_tol": 0.02}),
        ("metrics.pairing.max_gap_ms", {"max_factor": 1.0, "max_floor": 50.0}),
        ("metrics.lidar_vs_depth.agree_pct", {"abs_tol": 1.0}),
        ("metrics.lidar_vs_depth.conflict_pct", {"max_factor": 1.5, "max_floor": 3.0}),
        ("metrics.lidar_vs_depth.median_abs_err_m", {"max_factor": 2.0, "max_floor": 0.005}),
        ("metrics.floor.median_z_m", {"abs_tol": 0.005}),
    ],
}


def flatten(doc: object, prefix: str = "") -> Iterator[tuple[str, object]]:
    """Leaves and lists of a JSON document as (dotted path, value)."""
    if isinstance(doc, Mapping):
        for key, value in doc.items():
            yield from flatten(value, f"{prefix}.{key}" if prefix else str(key))
    else:
        yield prefix, doc


def lookup(doc: object, path: str) -> object:
    node = doc
    for part in path.split("."):
        if not isinstance(node, Mapping) or part not in node:
            return MISSING
        node = node[part]
    return node


@dataclass(frozen=True)
class Result:
    path: str
    ok: bool
    expected: str
    current: str


def _num(x: object) -> bool:
    return isinstance(x, int | float) and not isinstance(x, bool)


def check(spec: Mapping[str, object], current: object) -> Result:
    path = str(spec["path"])
    shown = "missing" if current is MISSING else json.dumps(current)
    if current is MISSING:
        return Result(path, False, _describe(spec), shown)
    if "equals" in spec:
        return Result(path, current == spec["equals"], _describe(spec), shown)
    if not _num(current) or (isinstance(current, float) and math.isnan(current)):
        return Result(path, False, _describe(spec), shown)
    ok = True
    if "value" in spec:
        value = float(spec["value"])
        tol = max(float(spec.get("abs_tol", 0.0)), float(spec.get("rel_tol", 0.0)) * abs(value))
        ok = abs(float(current) - value) <= tol
    if "max" in spec:
        ok = ok and float(current) <= float(spec["max"])
    if "min" in spec:
        ok = ok and float(current) >= float(spec["min"])
    return Result(path, ok, _describe(spec), shown)


def _describe(spec: Mapping[str, object]) -> str:
    if "equals" in spec:
        return f"== {json.dumps(spec['equals'])}"
    parts = []
    if "value" in spec:
        tol = []
        if "abs_tol" in spec:
            tol.append(f"+-{spec['abs_tol']}")
        if "rel_tol" in spec:
            tol.append(f"+-{100 * float(spec['rel_tol']):g}%")
        parts.append(f"{spec['value']} {' or '.join(tol)}".strip())
    if "max" in spec:
        parts.append(f"<= {spec['max']}")
    if "min" in spec:
        parts.append(f">= {spec['min']}")
    return ", ".join(parts)


def compare(doc: Mapping[str, object], baseline: Mapping[str, object]) -> list[Result]:
    if baseline.get("task") != doc.get("task"):
        raise ValueError(
            f"baseline is for task {baseline.get('task')!r}, run is {doc.get('task')!r}"
        )
    return [check(spec, lookup(doc, str(spec["path"]))) for spec in baseline["checks"]]


def make_baseline(doc: Mapping[str, object], source: str = "") -> dict[str, object]:
    """Checks for every path of the run that matches a rule of its task."""
    rules = RULES[str(doc["task"])]
    checks = []
    for path, value in flatten(doc):
        for pattern, rule in rules:
            if not fnmatch.fnmatchcase(path, pattern):
                continue
            spec: dict[str, object] = {"path": path}
            if rule.get("equals"):
                spec["equals"] = value
            elif "max_factor" in rule:
                spec["max"] = round(
                    max(float(rule["max_floor"]), float(rule["max_factor"]) * value), 3
                )
            else:
                spec["value"] = value
                spec.update({k: v for k, v in rule.items() if k in ("abs_tol", "rel_tol")})
            checks.append(spec)
            break
    return {"task": doc["task"], "source": source, "checks": checks}


def report(results: Sequence[Result]) -> str:
    width = max(len(r.path) for r in results)
    lines = [f"{'check':<{width}}  {'result':6}  {'current':>12}  expected"]
    for r in results:
        lines.append(
            f"{r.path:<{width}}  {'ok' if r.ok else 'FAIL':6}  {r.current:>12}  {r.expected}"
        )
    failed = sum(not r.ok for r in results)
    lines.append(f"{len(results) - failed}/{len(results)} checks pass")
    return "\n".join(lines)


def main(argv: Sequence[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("metrics", type=Path)
    p.add_argument("--baseline", type=Path, help="default: sim/runner/baselines/<task>.json")
    p.add_argument("--write-baseline", action="store_true", help="write the run as the baseline")
    a = p.parse_args(argv)

    doc = json.loads(a.metrics.read_text(encoding="utf-8"))
    problems = validate(doc)
    if problems:
        print(f"{a.metrics}: not a run envelope: {problems}", file=sys.stderr)
        return 2
    baseline_path = a.baseline or BASELINES / f"{doc['task']}.json"
    if a.write_baseline:
        env = doc["env"]
        source = f"{doc['started']}, Isaac Sim {env.get('isaac_sim')}, git {env.get('git')}"
        baseline = make_baseline(doc, source)
        baseline_path.parent.mkdir(parents=True, exist_ok=True)
        baseline_path.write_text(json.dumps(baseline, indent=2) + "\n", encoding="utf-8")
        print(f"{baseline_path}: {len(baseline['checks'])} checks")
        return 0
    baseline = json.loads(baseline_path.read_text(encoding="utf-8"))
    results = compare(doc, baseline)
    print(report(results))
    return 0 if all(r.ok for r in results) else 1


if __name__ == "__main__":
    sys.exit(main())
