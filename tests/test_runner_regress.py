"""J1: the run envelope, its schema, the runner's pure parts and the regression check."""

from __future__ import annotations

import json
from datetime import datetime
from pathlib import Path

import pytest

from sim.runner import regress
from sim.runner.run import TASK_MODULES, envelope, isaac_version, parse_args, scene_label
from sim.runner.schema import SCHEMA_ID, TASKS, validate

BASELINES = sorted(regress.BASELINES.glob("*.json"))
SCHEMA_FILE = Path(regress.__file__).with_name("run_metrics.schema.json")
ENV = {"isaac_sim": "6.2.0", "python": "3.12", "platform": "x", "git": "abc", "dirty": False}
TIMINGS = {"startup_s": 10.0, "task_s": 2.0, "total_s": 12.0}


def doc_for(task: str, metrics: dict, error: str | None = None) -> dict:
    return envelope(
        task, Path("scenes/cell.usda"), datetime(2026, 12, 18), metrics, TIMINGS, ENV, error
    )


def set_path(doc: dict, path: str, value: object) -> None:
    *parents, leaf = path.split(".")
    node = doc
    for part in parents:
        node = node.setdefault(part, {})
    node[leaf] = value


def doc_from_baseline(baseline: dict) -> dict:
    """A run document that meets every check of `baseline` exactly."""
    doc = doc_for(baseline["task"], {})
    for spec in baseline["checks"]:
        if "equals" in spec:
            value = spec["equals"]
        elif "value" in spec:
            value = spec["value"]
        else:
            value = spec.get("max", spec.get("min"))
        set_path(doc, spec["path"], value)
    return doc


# --- envelope and schema ----------------------------------------------------------------


def test_envelope_is_valid():
    doc = doc_for("coverage", {"x": 1})
    assert validate(doc) == []
    assert (
        doc["schema"] == SCHEMA_ID and doc["status"] == "ok" and doc["scene"] == "scenes/cell.usda"
    )
    assert doc["started"] == "2026-12-18T00:00:00"
    failed = doc_for("open", {}, error="boom")
    assert failed["status"] == "failed" and failed["error"] == "boom" and validate(failed) == []


@pytest.mark.parametrize(
    ("change", "message"),
    [
        (lambda d: d.pop("metrics"), "missing 'metrics'"),
        (lambda d: d.update(task="dance"), "unknown task"),
        (lambda d: d.update(schema="other/1"), "schema is"),
        (lambda d: d["timings"].update(task_s=-1), "timings.task_s"),
        (lambda d: d["timings"].update(total_s=True), "timings.total_s"),
        (lambda d: d["env"].pop("git"), "env.git"),
        (lambda d: d.update(status="maybe"), "unknown status"),
    ],
)
def test_validate_rejects(change, message):
    doc = doc_for("coverage", {})
    change(doc)
    assert any(message in e for e in validate(doc))


def test_schema_file_matches_python_rules():
    schema = json.loads(SCHEMA_FILE.read_text(encoding="utf-8"))
    assert schema["$id"] == SCHEMA_ID
    assert schema["properties"]["task"]["enum"] == list(TASKS)
    assert set(schema["required"]) == {
        "schema",
        "task",
        "scene",
        "started",
        "status",
        "timings",
        "env",
        "metrics",
    }
    assert schema["properties"]["timings"]["required"] == ["startup_s", "task_s", "total_s"]


# --- runner -----------------------------------------------------------------------------


def test_runner_args_pass_the_rest_to_the_task():
    args, rest = parse_args(["--task", "coverage", "--sets", "baseline_2", "--out", "x"])
    assert args.task == "coverage" and args.out == "x" and rest == ["--sets", "baseline_2"]
    with pytest.raises(SystemExit):
        parse_args(["--task", "dance"])


def test_every_task_has_a_module_with_run():
    import importlib

    for task, name in TASK_MODULES.items():
        module = importlib.import_module(name)
        assert callable(module.run) and callable(module.parse_args), task
        args = module.parse_args(["--scene", "scenes/cell.usda"])
        assert Path(args.scene) == Path("scenes/cell.usda")


def test_scene_label(tmp_path):
    from sim.cobot_cell.paths import REPO, SCENE

    assert scene_label(SCENE) == "scenes/cell.usda"
    assert scene_label(REPO / "scenes" / ".." / "scenes" / "cell.usda") == "scenes/cell.usda"
    outside = tmp_path / "x.usda"
    assert scene_label(outside) == str(outside)


def test_isaac_version(tmp_path):
    assert isaac_version(None) is None
    assert isaac_version(tmp_path) is None
    (tmp_path / "VERSION").write_text("6.2.0-rc.14\n", encoding="utf-8")
    assert isaac_version(tmp_path) == "6.2.0-rc.14"


# --- regression -------------------------------------------------------------------------


def test_flatten_and_lookup():
    doc = {"a": {"b": 1, "c": [1, 2]}, "d": "x"}
    assert dict(regress.flatten(doc)) == {"a.b": 1, "a.c": [1, 2], "d": "x"}
    assert regress.lookup(doc, "a.b") == 1
    assert regress.lookup(doc, "a.z") is regress.MISSING
    assert regress.lookup(doc, "d.e") is regress.MISSING


@pytest.mark.parametrize(
    ("spec", "current", "ok"),
    [
        ({"value": 10.0, "abs_tol": 0.5}, 10.4, True),
        ({"value": 10.0, "abs_tol": 0.5}, 10.6, False),
        ({"value": 10.0, "rel_tol": 0.1}, 11.0, True),
        ({"value": 10.0, "rel_tol": 0.1}, 11.1, False),
        ({"value": 0.1, "rel_tol": 0.1, "abs_tol": 0.05}, 0.14, True),  # abs floor wins
        ({"max": 1.0}, 0.9, True),
        ({"max": 1.0}, 1.1, False),
        ({"min": 1.0}, 0.9, False),
        ({"equals": []}, [], True),
        ({"equals": []}, ["x.usd"], False),
        ({"value": 1.0, "abs_tol": 1.0}, "1.0", False),  # not a number
        ({"value": 1.0, "abs_tol": 1.0}, True, False),  # bools are not numbers
        ({"value": 1.0, "abs_tol": 1.0}, regress.MISSING, False),
    ],
)
def test_check(spec, current, ok):
    assert regress.check({"path": "p", **spec}, current).ok is ok


def test_make_baseline_uses_task_rules():
    metrics = {
        "grid": {"samples": 100},
        "sets": {
            "s": {"zones": {"Z": {"covered_pct": 50.0, "eval_s": 0.3, "per_camera_pct": {"a": 1}}}}
        },
    }
    baseline = regress.make_baseline(doc_for("coverage", metrics), "src")
    by_path = {c["path"]: c for c in baseline["checks"]}
    assert by_path["metrics.grid.samples"] == {"path": "metrics.grid.samples", "equals": 100}
    assert by_path["metrics.sets.s.zones.Z.covered_pct"]["abs_tol"] == 0.5
    assert "metrics.sets.s.zones.Z.eval_s" not in by_path  # timings are not checked
    assert by_path["status"]["equals"] == "ok"
    open_checks = regress.make_baseline(doc_for("open", {"open_s": 0.1}))["checks"]
    assert {"path": "metrics.open_s", "max": 1.0} in open_checks


def test_task_mismatch_raises():
    with pytest.raises(ValueError):
        regress.compare(doc_for("open", {}), {"task": "coverage", "checks": []})


@pytest.mark.parametrize("path", BASELINES, ids=lambda p: p.stem)
def test_committed_baselines(path):
    baseline = json.loads(path.read_text(encoding="utf-8"))
    assert baseline["task"] == path.stem and baseline["task"] in TASKS
    assert baseline["checks"] and any(c["path"] == "status" for c in baseline["checks"])
    doc = doc_from_baseline(baseline)
    assert validate(doc) == []
    assert all(r.ok for r in regress.compare(doc, baseline))


def test_regression_fails_on_a_deliberate_change(tmp_path, capsys):
    baseline_path = regress.BASELINES / "coverage.json"
    baseline = json.loads(baseline_path.read_text(encoding="utf-8"))
    doc = doc_from_baseline(baseline)
    run = tmp_path / "metrics.json"
    run.write_text(json.dumps(doc), encoding="utf-8")
    assert regress.main([str(run)]) == 0

    path = "metrics.sets.proposed_4.zones.Workstation.covered_at_res_pct"
    set_path(doc, path, regress.lookup(doc, path) - 5.0)  # e.g. a camera moved
    run.write_text(json.dumps(doc), encoding="utf-8")
    assert regress.main([str(run)]) == 1
    assert "FAIL" in capsys.readouterr().out


def test_regress_cli_rejects_non_envelope(tmp_path):
    bad = tmp_path / "m.json"
    bad.write_text("{}", encoding="utf-8")
    assert regress.main([str(bad)]) == 2


def test_write_baseline_round_trip(tmp_path):
    run = tmp_path / "metrics.json"
    run.write_text(
        json.dumps(doc_for("open", {"prims": 3, "unresolved_references": []})), encoding="utf-8"
    )
    out = tmp_path / "open.json"
    assert regress.main([str(run), "--baseline", str(out), "--write-baseline"]) == 0
    assert regress.main([str(run), "--baseline", str(out)]) == 0
