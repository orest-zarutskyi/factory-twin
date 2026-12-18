"""Compare our validator (B1) with NVIDIA's SimReady validator (B3).

The official rules ship with Isaac Sim 6.2 as two wheels inside the
`isaacsim.asset.validation` extension: `simready-foundation-tier-core` and
`simready-foundation-tier-isaac`. Each tier holds profiles (TOML: profile ->
versions -> features) and features (JSON: feature -> requirement codes). The
loader that would register them with `usd_validation_nvidia` is not shipped, so
`--profile Prop-Robotics-Physx` is rejected by the CLI. This module resolves a
profile to requirement codes from those files; `sim/simready/official_validate.py`
runs the official engine with them inside Kit and writes one JSON with both
validators' issues per asset. Everything here is pure Python and runs in the venv.

    python -m pipeline.simready.compare <official_validate.json> [--md out.md]
"""

from __future__ import annotations

import argparse
import json
import re
import sys
import tomllib
from collections import Counter
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path

# Registry namespaces, most specific first: the SimReady tiers re-register many
# `com.nvidia.usd` requirements under their own namespace with tier validators.
NAMESPACES = ("com.nvidia.simready.", "com.nvidia.usd.")
GOOD = "good"
# Official severities: FAILURE = the asset breaks the requirement, WARNING = advice,
# ERROR = the checker itself raised (a crash, not a finding).
FINDING = ("FAILURE", "WARNING")


@dataclass(frozen=True)
class FeatureSpec:
    id: str
    version: str
    optional: bool
    requirements: tuple[str, ...]


def version_key(version: str) -> tuple[int, ...]:
    return tuple(int(x) for x in re.findall(r"\d+", version))


def short_code(code: str) -> str:
    for ns in NAMESPACES:
        if code.startswith(ns):
            return code[len(ns) :]
    return code


def load_features(tier_dirs: Iterable[Path]) -> dict[tuple[str, str], dict]:
    features: dict[tuple[str, str], dict] = {}
    for tier in tier_dirs:
        for path in sorted((tier / "features").glob("*.json")):
            data = json.loads(path.read_text(encoding="utf-8"))
            features[(data["id"], data["version"])] = data
    return features


def load_profiles(tier_dirs: Iterable[Path]) -> dict[str, dict[str, list]]:
    """Profile name -> version -> list of feature entries, as in the tier TOML files."""
    profiles: dict[str, dict[str, list]] = {}
    for tier in tier_dirs:
        for path in sorted((tier / "profiles").glob("*.toml")):
            data = tomllib.loads(path.read_text(encoding="utf-8"))
            for name, versions in data.items():
                for version, body in versions.items():
                    if isinstance(body, dict) and "features" in body:
                        profiles.setdefault(name, {})[version] = body["features"]
    return profiles


def resolve_profile(
    tier_dirs: Sequence[Path], name: str, version: str | None = None
) -> tuple[str, list[FeatureSpec]]:
    """Profile -> (version used, features with their requirement codes); latest by default."""
    profiles = load_profiles(tier_dirs)
    if name not in profiles:
        raise ValueError(f"unknown profile {name!r}; known: {', '.join(sorted(profiles))}")
    versions = profiles[name]
    version = version or max(versions, key=version_key)
    if version not in versions:
        raise ValueError(f"profile {name!r} has no version {version}; known: {', '.join(versions)}")
    features = load_features(tier_dirs)
    out = []
    for entry in versions[version]:
        optional = bool(entry.get("optional", False))
        ((fid, spec),) = [(k, v) for k, v in entry.items() if k != "optional"]
        data = features.get((fid, spec["version"]))
        if data is None:
            raise ValueError(f"profile {name} {version}: feature {fid} {spec['version']} not found")
        out.append(FeatureSpec(fid, spec["version"], optional, tuple(data["requirements"])))
    return version, out


def profile_codes(features: Sequence[FeatureSpec]) -> list[str]:
    """Requirement codes of a profile in order, without repeats."""
    return list(dict.fromkeys(c for f in features for c in f.requirements))


# --- comparison --------------------------------------------------------------------------


def ours_by_code(report: dict) -> Counter:
    """Our report -> issue count per rule id."""
    return Counter(i["rule"] for i in report["issues"])


def official_by_code(issues: Sequence[dict]) -> Counter:
    """Official issues -> finding count per short requirement code (crashes excluded)."""
    return Counter(
        i["requirement"] for i in issues if i["severity"] in FINDING and i["requirement"]
    )


def official_crashes(issues: Sequence[dict]) -> list[dict]:
    return [i for i in issues if i["severity"] == "ERROR"]


def fixture_rule(asset: str) -> str | None:
    """`tests/.../RB_COL_001.usda` -> `RB.COL.001`; None for the reference fixture."""
    stem = Path(asset).stem
    return None if stem == GOOD else stem.replace("_", ".")


def fixture_matrix(assets: Sequence[dict], requirements: dict[str, dict]) -> list[dict]:
    """For each broken fixture: did each validator flag the broken rule (and not on `good`)?

    `assets` are entries of the official_validate JSON for the fixture folder.
    Codes the official engine flags on the fixture but not on `good` are listed as `official_extra`:
    what it saw instead, or as well.
    """
    by_rule = {fixture_rule(a["asset"]): a for a in assets}
    good = by_rule.get(None)
    if good is None:
        raise ValueError("fixture set has no good.usda")
    good_ours, good_off = ours_by_code(good["ours"]), official_by_code(good["issues"])
    rows = []
    for rule, a in sorted((k, v) for k, v in by_rule.items() if k):
        ours, off = ours_by_code(a["ours"]), official_by_code(a["issues"])
        req = requirements.get(rule)
        row = {
            "rule": rule,
            "ours": rule in ours and rule not in good_ours,
            "official_has": req is not None,
            "official_in_profile": bool(req and req["in_profile"]),
            "official": rule in off and rule not in good_off,
            "official_on_good": rule in good_off,
            "official_extra": sorted(c for c in off if c not in good_off and c != rule),
            "official_crashes": len(official_crashes(a["issues"])),
        }
        row["verdict"] = verdict(row)
        rows.append(row)
    return rows


def verdict(row: dict) -> str:
    if not row["official_has"]:
        return "no official rule"
    if row["official_on_good"]:
        return "official flags good too"
    if row["ours"] and row["official"]:
        return "agree"
    if row["ours"] and not row["official"]:
        return "ours only"
    if row["official"]:
        return "official only"
    return "neither"


def asset_diff(entry: dict, requirements: dict[str, dict]) -> list[dict]:
    """Per requirement code: our issue count vs official finding count on one asset."""
    ours, off = ours_by_code(entry["ours"]), official_by_code(entry["issues"])
    rows = []
    for code in sorted(set(ours) | set(off)):
        req = requirements.get(code)
        rows.append(
            {
                "code": code,
                "ours": ours.get(code, 0),
                "official": off.get(code, 0),
                "in_profile": bool(req and req["in_profile"]),
                "validator": req["validator"] if req else "",
            }
        )
    return rows


# --- formatting ---------------------------------------------------------------------------


def _mark(flag: bool) -> str:
    return "yes" if flag else "no"


def format_fixture_table(rows: Sequence[dict]) -> str:
    lines = [
        "| Fixture (rule broken) | Ours | Official | In profile | Verdict | Official also flags |",
        "|---|---|---|---|---|---|",
    ]
    for r in rows:
        official = (
            "-"
            if not r["official_has"]
            else "on good too"
            if r["official_on_good"]
            else _mark(r["official"])
        )
        lines.append(
            f"| {r['rule']} | {_mark(r['ours'])} | {official} | {_mark(r['official_in_profile'])} "
            f"| {r['verdict']} | {', '.join(r['official_extra']) or '-'} |"
        )
    return "\n".join(lines)


def format_asset_table(rows: Sequence[dict]) -> str:
    lines = ["| Code | Ours | Official | In profile | Official checker |", "|---|---|---|---|---|"]
    for r in rows:
        lines.append(
            f"| {r['code']} | {r['ours']} | {r['official']} "
            f"| {_mark(r['in_profile'])} | {r['validator']} |"
        )
    return "\n".join(lines)


def summarize(rows: Sequence[dict]) -> dict[str, int]:
    return dict(Counter(r["verdict"] for r in rows))


def format_report(data: dict) -> str:
    requirements = {r["code"]: r for r in data["requirements"]}
    fixtures = [a for a in data["assets"] if a.get("group") == "fixtures"]
    others = [a for a in data["assets"] if a.get("group") != "fixtures"]
    out = [
        f"Official profile: {data['profile']} {data['version']} ({len(requirements)} requirements)"
    ]
    if fixtures:
        rows = fixture_matrix(fixtures, requirements)
        out += ["", "Fixtures:", format_fixture_table(rows), "", f"Summary: {summarize(rows)}"]
    for a in others:
        out += [
            "",
            f"{a['asset']} (official {a['elapsed_s']:.2f} s, ours {a['ours']['elapsed_s']:.2f} s):",
        ]
        out.append(format_asset_table(asset_diff(a, requirements)))
        crashes = official_crashes(a["issues"])
        if crashes:
            out.append(
                f"Official checker crashes: {len(crashes)} "
                f"({', '.join(sorted({c['rule'] for c in crashes}))})"
            )
    return "\n".join(out)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("report", type=Path, help="JSON written by sim.simready.official_validate")
    parser.add_argument("--md", type=Path, help="also write the tables to this file")
    args = parser.parse_args(argv)
    text = format_report(json.loads(args.report.read_text(encoding="utf-8")))
    print(text)
    if args.md:
        args.md.write_text(text + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
