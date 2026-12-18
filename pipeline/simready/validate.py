"""Validate a USD asset against the SimReady rules in `pipeline.simready.rules`.

    python -m pipeline.simready.validate <asset.usd> [--json report.json] [--rules UN.001,VG.002]
    python -m pipeline.simready.validate <asset.usd> --fix <profile.toml> [--out fixed.usd]
    python -m pipeline.simready.validate --list

With --fix the asset is validated, fixed into a new file (default: <stem>_simready.usd next
to it), validated again, and a before/after summary is printed.
Exit code: 0 when no rule reports an error (warnings allowed), 1 otherwise.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from collections.abc import Sequence
from pathlib import Path

from pxr import Usd

from pipeline.simready.rules import ERROR, RULES, WARNING, Context, Rule

SHOWN_PER_RULE = 3


def select_rules(ids: Sequence[str] | None) -> list[Rule]:
    """Rules in registry order, or the requested IDs; unknown IDs raise ValueError."""
    if not ids:
        return list(RULES.values())
    unknown = [i for i in ids if i not in RULES]
    if unknown:
        raise ValueError(f"unknown rule IDs: {', '.join(unknown)}")
    return [RULES[i] for i in ids]


def validate(path: str | Path, rule_ids: Sequence[str] | None = None) -> dict[str, object]:
    """Run the rules on an asset and return a JSON-ready report."""
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(path)
    rules = select_rules(rule_ids)
    start = time.perf_counter()
    stage = Usd.Stage.Open(str(path), Usd.Stage.LoadAll)
    if stage is None:
        raise ValueError(f"cannot open {path} as a USD stage")
    ctx = Context(stage)
    results, issues = [], []
    for r in rules:
        found = [
            {"rule": r.id, "severity": r.severity, "path": where, "message": message}
            for where, message in r.check(ctx)
        ]
        issues += found
        results.append(
            {
                "id": r.id,
                "group": r.group,
                "severity": r.severity,
                "title": r.title,
                "nvidia": r.nvidia,
                "status": "pass" if not found else ("fail" if r.severity == ERROR else "warn"),
                "issues": len(found),
            }
        )
    errors = sum(1 for i in issues if i["severity"] == ERROR)
    warnings = sum(1 for i in issues if i["severity"] == WARNING)
    return {
        "asset": str(path),
        "passed": errors == 0,
        "summary": {
            "rules": len(rules),
            "rules_failed": [r["id"] for r in results if r["status"] == "fail"],
            "rules_warned": [r["id"] for r in results if r["status"] == "warn"],
            "errors": errors,
            "warnings": warnings,
        },
        "elapsed_s": round(time.perf_counter() - start, 3),
        "rules": results,
        "issues": issues,
    }


def format_report(report: dict[str, object]) -> str:
    lines = [f"asset: {report['asset']}"]
    for r in report["rules"]:
        mark = {"pass": "PASS", "fail": "FAIL", "warn": "WARN"}[r["status"]]
        count = f" ({r['issues']})" if r["issues"] else ""
        lines.append(f"  {mark}  {r['id']:<11} {r['title']}{count}")
        shown = [i for i in report["issues"] if i["rule"] == r["id"]][:SHOWN_PER_RULE]
        lines += [f"          {i['path']}: {i['message']}" for i in shown]
        if r["issues"] > SHOWN_PER_RULE:
            lines.append(f"          ... {r['issues'] - SHOWN_PER_RULE} more")
    s = report["summary"]
    verdict = "PASSED" if report["passed"] else "FAILED"
    lines.append(
        f"{verdict}: {s['errors']} errors, {s['warnings']} warnings, "
        f"{len(s['rules_failed'])}/{s['rules']} rules failed ({report['elapsed_s']} s)"
    )
    return "\n".join(lines)


def format_rule_list() -> str:
    lines = ["| ID | Group | Severity | Check | NVIDIA ID |", "|---|---|---|---|---|"]
    for r in RULES.values():
        lines.append(
            f"| {r.id} | {r.group} | {r.severity} | {r.title} | {r.nvidia or 'own rule'} |"
        )
    return "\n".join(lines)


def format_fix(before: dict, after: dict, summary: dict) -> str:
    """Rule status changes plus what the fixer authored."""
    old = {r["id"]: r["status"] for r in before["rules"]}
    lines = ["fix:"]
    for r in after["rules"]:
        if old[r["id"]] != r["status"]:
            lines.append(f"  {r['id']:<11} {old[r['id']]} -> {r['status']}")
    if len(lines) == 1:
        lines.append("  no rule changed status")
    c = summary["colliders"]
    lines.append(f"  colliders: {c['sources']} source meshes ({c['drawn']} drawn)")
    if summary.get("rigid_body_added"):
        lines.append(f"  rigid body: {summary['rigid_body_added']}")
    if summary.get("kilograms_per_unit_set"):
        lines.append("  kilogramsPerUnit = 1")
    lb = summary["labels"]
    by_label = ", ".join(f"{k} {v}" for k, v in lb["by_label"].items()) or "-"
    lines.append(f"  labels: {lb['prims']} prims ({by_label}); conflicts {lb['conflicts']}")
    pm = summary["physics_materials"]
    lines.append(
        f"  physics materials: {', '.join(pm['created']) or '-'} on {pm['bound_prims']} prims"
    )
    m = summary["mass"]
    by_mat = ", ".join(f"{k} {v}" for k, v in m["by_material_kg"].items())
    lines.append(f"  mass: estimated {m['estimated_kg']} kg ({by_mat})")
    for body, kg in m["set_on_bodies"].items():
        lines.append(f"    set on {body}: {kg} kg")
    if summary["render_materials_bound"]:
        lines.append(f"  render materials bound: {summary['render_materials_bound']}")
    return "\n".join(lines)


def run_fix(asset: Path, profile_path: Path, out: Path | None, ids) -> dict[str, object]:
    from pipeline.simready.fix import fix, load_profile

    profile = load_profile(profile_path)
    out = out or asset.with_name(f"{asset.stem}_simready.usd")
    before = validate(asset, ids)
    summary = fix(asset, out, profile)
    after = validate(out, ids)
    return {"output": str(out), "before": before, "fix": summary, "after": after}


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("asset", nargs="?", help="USD file to validate")
    parser.add_argument("--json", type=Path, help="write the full report here")
    parser.add_argument("--rules", help="comma-separated rule IDs (default: all)")
    parser.add_argument("--list", action="store_true", help="print the rules as a table")
    parser.add_argument("--fix", type=Path, metavar="PROFILE", help="fix with this TOML profile")
    parser.add_argument("--out", type=Path, help="fixed asset (default: <stem>_simready.usd)")
    args = parser.parse_args(argv)
    if args.list:
        print(format_rule_list())
        return 0
    if not args.asset:
        parser.error("asset is required unless --list is given")
    ids = [i.strip() for i in args.rules.split(",") if i.strip()] if args.rules else None
    try:
        if args.fix:
            result = run_fix(Path(args.asset), args.fix, args.out, ids)
            report = result["after"]
            print(format_report(result["before"]))
            print(format_fix(result["before"], report, result["fix"]))
            print(f"output: {result['output']}")
        else:
            result = report = validate(args.asset, ids)
    except (FileNotFoundError, ValueError) as exc:
        parser.error(str(exc))
    print(format_report(report))
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(result, indent=2), encoding="utf-8")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
