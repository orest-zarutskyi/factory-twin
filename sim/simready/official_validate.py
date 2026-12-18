"""Run NVIDIA's SimReady validator and ours on the same assets (B3).

Isaac Sim 6.2 ships the official rules in `isaacsim.asset.validation` (tiers core and
isaac, run by `usd_validation_nvidia` from `omni.asset_validator.core`), but not the
loader that registers profiles, so the CLI's `--profile` list is empty. This script
resolves the profile from the tier files (`pipeline.simready.compare.resolve_profile`),
enables its requirements on a `ValidationEngine`, plus the official requirements that
share an ID with one of our rules, and validates each asset with both validators.

    <ISAAC_SIM_ROOT>\\python.bat -m sim.simready.official_validate \\
        [--fixtures tests/fixtures/simready] [asset.usd ...] [--profile Prop-Robotics-Physx]

Writes `official_validate.json` (both reports per asset) and `comparison.md`
to `MEDIA_ROOT/runs/official_validate/<timestamp>/` or `--out`.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from collections.abc import Sequence
from datetime import datetime
from pathlib import Path

from pipeline.config import get_settings
from pipeline.simready.compare import (
    NAMESPACES,
    format_report,
    profile_codes,
    resolve_profile,
    short_code,
)
from sim.runner.kit import app_config
from sim.runner.metrics import resolve_out_dir

RUN_NAME = "official_validate"
EXTENSION = "isaacsim.asset.validation"
TIERS = ("tier_core", "tier_isaac")
USD_SUFFIXES = (".usd", ".usda", ".usdc")


def tier_dirs(isaac_root: Path) -> list[Path]:
    base = isaac_root / "exts" / EXTENSION / "pip_prebundle" / "simready" / "foundation"
    return [base / t for t in TIERS]


def tier_versions(isaac_root: Path) -> dict[str, str]:
    """Installed tier wheel versions, from their dist-info folder names."""
    prebundle = isaac_root / "exts" / EXTENSION / "pip_prebundle"
    out = {}
    for d in prebundle.glob("simready_foundation_*.dist-info"):
        name, version = d.name.removesuffix(".dist-info").rsplit("-", 1)
        out[name] = version
    return out


def collect_assets(fixtures: Path | None, assets: Sequence[Path]) -> list[tuple[str, Path]]:
    """(group, path) pairs: every USD file in the fixture folder, then the named assets."""
    out: list[tuple[str, Path]] = []
    if fixtures is not None:
        out += [
            ("fixtures", p)
            for p in sorted(fixtures.iterdir(), key=lambda p: p.name)
            if p.suffix in USD_SUFFIXES
        ]
    out += [("assets", p) for p in assets]
    for _, p in out:
        if not p.is_file():
            raise FileNotFoundError(p)
    return out


def issue_location(at) -> str:
    """Prim or property path of an official issue; empty for stage- and layer-level issues."""
    path = getattr(at, "path", None)
    return str(path) if path else ""


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("assets", nargs="*", type=Path, help="USD files to validate")
    parser.add_argument(
        "--fixtures", type=Path, help="folder with good.usda and one broken fixture per rule"
    )
    parser.add_argument("--profile", default="Prop-Robotics-Physx")
    parser.add_argument("--version", help="profile version (default: latest)")
    parser.add_argument("--no-extra", action="store_true", help="only the profile's requirements")
    parser.add_argument(
        "--out", help="output folder (default: MEDIA_ROOT/runs/official_validate/<ts>)"
    )
    args = parser.parse_args(argv)
    if not args.assets and args.fixtures is None:
        parser.error("give assets and/or --fixtures")
    return args


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    settings = get_settings().require("isaac_sim_root")
    assets = collect_assets(args.fixtures, args.assets)
    media_root = None if args.out else settings.require("media_root").media_root
    out_dir = resolve_out_dir(args.out, media_root, RUN_NAME, datetime.now())
    version, features = resolve_profile(
        tier_dirs(settings.isaac_sim_root), args.profile, args.version
    )

    from isaacsim import SimulationApp

    simulation_app = SimulationApp(app_config(settings))

    from isaacsim.core.experimental.utils.app import enable_extension

    enable_extension(EXTENSION)
    for _ in range(3):  # let the extension import the tier capability hubs
        simulation_app.update()

    import usd_validation_nvidia as nv

    from pipeline.simready.rules import RULES
    from pipeline.simready.validate import validate as validate_ours

    registry = nv.RequirementsRegistry()

    def find(code: str):
        for ns in NAMESPACES:
            req = registry.find_requirement(ns + code)
            if req is not None:
                return req
        return None

    in_profile = profile_codes(features)
    wanted = in_profile + ([] if args.no_extra else [c for c in RULES if c not in in_profile])
    engine = nv.ValidationEngine(init_rules=False)
    requirements = []
    for code in wanted:
        req = find(code)
        validator = registry.get_validator(req) if req is not None else None
        if req is not None and validator is not None:
            engine.enable_requirement(req)
        if req is not None or code in in_profile:
            requirements.append(
                {
                    "code": code,
                    "full_code": req.code if req is not None else "",
                    "in_profile": code in in_profile,
                    "validator": validator.__name__ if validator is not None else "",
                }
            )

    results = []
    for group, path in assets:
        t0 = time.perf_counter()
        official = engine.validate(str(path))
        elapsed = time.perf_counter() - t0
        issues = [
            {
                "severity": i.severity.name,
                "rule": getattr(i.rule, "__name__", "") if i.rule else "",
                "requirement": short_code(i.requirement.code) if i.requirement is not None else "",
                "path": issue_location(i.at),
                "message": i.message or "",
            }
            for i in official.issues
        ]
        ours = validate_ours(path)
        results.append(
            {
                "group": group,
                "asset": str(path),
                "elapsed_s": elapsed,
                "issues": issues,
                "ours": ours,
            }
        )
        print(
            f"{path.name}: official {len(issues)} issues in {elapsed:.2f} s, "
            f"ours {len(ours['issues'])}"
        )

    data = {
        "profile": args.profile,
        "version": version,
        "validator_version": nv.__version__,
        "tiers": tier_versions(settings.isaac_sim_root),
        "features": [
            {
                "id": f.id,
                "version": f.version,
                "optional": f.optional,
                "requirements": list(f.requirements),
            }
            for f in features
        ],
        "requirements": requirements,
        "assets": results,
    }
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "official_validate.json").write_text(
        json.dumps(data, indent=2) + "\n", encoding="utf-8"
    )
    text = format_report(data)
    (out_dir / "comparison.md").write_text(text + "\n", encoding="utf-8")
    print(text)
    print(f"report: {out_dir}")
    simulation_app.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
