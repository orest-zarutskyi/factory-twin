"""Tests for the comparison with NVIDIA's validator (B3). Pure Python, no Kit."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from pipeline.simready import compare
from sim.simready import official_validate as ov


def _tier(root: Path, name: str, features: list[dict], profiles: str) -> Path:
    tier = root / name
    (tier / "features").mkdir(parents=True)
    (tier / "profiles").mkdir()
    for f in features:
        (tier / "features" / f"{f['id']}-{f['version']}.json").write_text(json.dumps(f))
    (tier / "profiles" / "p.toml").write_text(profiles)
    return tier


@pytest.fixture
def tiers(tmp_path: Path) -> list[Path]:
    core = _tier(
        tmp_path,
        "tier_core",
        [
            {"id": "FET_A", "version": "0.1.0", "requirements": ["UN.006", "UN.007"]},
            {"id": "FET_A", "version": "0.2.0", "requirements": ["UN.006", "UN.007", "VG.002"]},
            {"id": "FET_B", "version": "0.1.0", "requirements": ["UN.007", "RB.001"]},
        ],
        "[Prop]\n"
        '"1.0.0" = {features = [{"FET_A" = {version = "0.1.0"}}]}\n'
        '"1.10.0" = {features = [{"FET_A" = {version = "0.2.0"}}, '
        '{"FET_B" = {version = "0.1.0"}, optional=true}]}\n',
    )
    isaac = _tier(tmp_path, "tier_isaac", [], "")
    return [core, isaac]


def test_resolve_profile_latest_version_by_number(tiers):
    version, features = compare.resolve_profile(tiers, "Prop")
    assert version == "1.10.0"  # numeric, not string order ("1.10" > "1.0")
    assert [(f.id, f.version, f.optional) for f in features] == [
        ("FET_A", "0.2.0", False),
        ("FET_B", "0.1.0", True),
    ]
    assert compare.profile_codes(features) == ["UN.006", "UN.007", "VG.002", "RB.001"]


def test_resolve_profile_explicit_version(tiers):
    version, features = compare.resolve_profile(tiers, "Prop", "1.0.0")
    assert version == "1.0.0"
    assert compare.profile_codes(features) == ["UN.006", "UN.007"]


@pytest.mark.parametrize(
    ("name", "version", "match"),
    [("Nope", None, "unknown profile"), ("Prop", "9.9.9", "no version")],
)
def test_resolve_profile_errors(tiers, name, version, match):
    with pytest.raises(ValueError, match=match):
        compare.resolve_profile(tiers, name, version)


def test_resolve_profile_missing_feature(tmp_path):
    tier = _tier(
        tmp_path, "t", [], '[P]\n"1.0.0" = {features = [{"FET_X" = {version = "0.1.0"}}]}\n'
    )
    with pytest.raises(ValueError, match="FET_X"):
        compare.resolve_profile([tier], "P")


def test_short_code():
    assert compare.short_code("com.nvidia.simready.RB.COL.001") == "RB.COL.001"
    assert compare.short_code("com.nvidia.usd.VG.019") == "VG.019"
    assert compare.short_code("UN.006") == "UN.006"


def test_fixture_rule():
    assert compare.fixture_rule("tests/fixtures/simready/RB_COL_001.usda") == "RB.COL.001"
    assert compare.fixture_rule("x/good.usda") is None


def _ours(*rules: str) -> dict:
    return {"elapsed_s": 0.1, "issues": [{"rule": r, "severity": "error"} for r in rules]}


def _off(*codes: str, severity: str = "FAILURE") -> list[dict]:
    return [
        {"severity": severity, "requirement": c, "rule": "X", "path": "", "message": ""}
        for c in codes
    ]


def _asset(name: str, ours: dict, issues: list[dict]) -> dict:
    return {
        "group": "fixtures",
        "asset": f"f/{name}.usda",
        "elapsed_s": 0.05,
        "ours": ours,
        "issues": issues,
    }


REQS = {
    "UN.006": {"code": "UN.006", "in_profile": True, "validator": "UpAxisZChecker"},
    "UN.003": {"code": "UN.003", "in_profile": False, "validator": "KilogramsPerUnitChecker"},
    "SL.001": {
        "code": "SL.001",
        "in_profile": False,
        "validator": "SemanticLabelsCapabilityChecker",
    },
}


def test_fixture_matrix_verdicts():
    assets = [
        _asset("good", _ours(), _off("NP.006", "SL.001")),
        _asset("UN_006", _ours("UN.006"), _off("NP.006", "SL.001", "UN.006", "HI.003")),
        _asset("UN_003", _ours("UN.003"), _off("NP.006", "SL.001")),
        _asset("SL_001", _ours("SL.001"), _off("NP.006", "SL.001")),
        _asset("FT_MAT_001", _ours("FT.MAT.001"), _off("NP.006", "SL.001") + _off("VM.MAT.001")),
    ]
    rows = {r["rule"]: r for r in compare.fixture_matrix(assets, REQS)}
    assert rows["UN.006"]["verdict"] == "agree"
    assert rows["UN.006"]["official_extra"] == ["HI.003"]
    assert rows["UN.003"]["verdict"] == "ours only"
    assert rows["SL.001"]["verdict"] == "official flags good too"
    assert rows["FT.MAT.001"]["verdict"] == "no official rule"
    assert compare.summarize(rows.values()) == {
        "agree": 1,
        "ours only": 1,
        "official flags good too": 1,
        "no official rule": 1,
    }


def test_crashes_are_not_findings():
    assets = [
        _asset("good", _ours(), []),
        _asset("UN_006", _ours("UN.006"), _off("UN.006", severity="ERROR")),
    ]
    (row,) = compare.fixture_matrix(assets, REQS)
    assert row["verdict"] == "ours only"
    assert row["official_crashes"] == 1


def test_fixture_matrix_needs_good():
    with pytest.raises(ValueError, match="good"):
        compare.fixture_matrix([_asset("UN_006", _ours("UN.006"), [])], REQS)


def test_asset_diff_counts():
    entry = _asset("t", _ours("SL.001", "SL.001", "UN.003"), _off("SL.001", "SL.001", "NP.005"))
    rows = {r["code"]: r for r in compare.asset_diff(entry, REQS)}
    assert (rows["SL.001"]["ours"], rows["SL.001"]["official"]) == (2, 2)
    assert (rows["UN.003"]["ours"], rows["UN.003"]["official"]) == (1, 0)
    assert (rows["NP.005"]["ours"], rows["NP.005"]["official"], rows["NP.005"]["validator"]) == (
        0,
        1,
        "",
    )


def test_format_report_and_cli(tmp_path, capsys):
    data = {
        "profile": "Prop",
        "version": "1.0.0",
        "requirements": list(REQS.values()),
        "assets": [
            _asset("good", _ours(), []),
            _asset("UN_006", _ours("UN.006"), _off("UN.006")),
            {
                "group": "assets",
                "asset": "a.usd",
                "elapsed_s": 1.0,
                "ours": _ours("SL.001"),
                "issues": _off("SL.001"),
            },
        ],
    }
    report = tmp_path / "r.json"
    report.write_text(json.dumps(data))
    md = tmp_path / "c.md"
    assert compare.main([str(report), "--md", str(md)]) == 0
    out = capsys.readouterr().out
    assert "| UN.006 | yes | yes | yes | agree | - |" in out
    assert "| SL.001 | 1 | 1 | no | SemanticLabelsCapabilityChecker |" in out
    assert md.read_text(encoding="utf-8").strip() == out.strip()


# --- official_validate pure helpers ---------------------------------------------------------


def test_collect_assets(tmp_path):
    fx = tmp_path / "fx"
    fx.mkdir()
    for name in ("good.usda", "UN_006.usda", "build.py"):
        (fx / name).write_text("")
    asset = tmp_path / "a.usd"
    asset.write_text("")
    got = ov.collect_assets(fx, [asset])
    assert [(g, p.name) for g, p in got] == [
        ("fixtures", "UN_006.usda"),
        ("fixtures", "good.usda"),
        ("assets", "a.usd"),
    ]
    with pytest.raises(FileNotFoundError):
        ov.collect_assets(None, [tmp_path / "missing.usd"])


def test_tier_paths_and_versions(tmp_path):
    prebundle = tmp_path / "exts" / ov.EXTENSION / "pip_prebundle"
    (prebundle / "simready_foundation_tier_core-0.0.1a6.dist-info").mkdir(parents=True)
    assert ov.tier_versions(tmp_path) == {"simready_foundation_tier_core": "0.0.1a6"}
    assert [p.name for p in ov.tier_dirs(tmp_path)] == ["tier_core", "tier_isaac"]


def test_issue_location():
    class At:
        path = "/Asset/Body"

    assert ov.issue_location(At()) == "/Asset/Body"
    assert ov.issue_location(object()) == ""


def test_parse_args():
    args = ov.parse_args(["--fixtures", "fx", "a.usd"])
    assert args.profile == "Prop-Robotics-Physx" and args.version is None
    assert args.fixtures == Path("fx") and args.assets == [Path("a.usd")]
    with pytest.raises(SystemExit):
        ov.parse_args([])
