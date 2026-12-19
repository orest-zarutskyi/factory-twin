"""The run-metrics envelope written by `sim.runner.run` (J1). Pure: no Kit.

Every run writes one `metrics.json`:

    {
      "schema": "factory-twin.run/1",
      "task": "coverage",                     # open | coverage | trajectory
      "scene": "scenes/cell.usda",            # relative to the repo when inside it
      "started": "2026-12-18T23:40:00",
      "status": "ok",                         # ok | failed
      "timings": {"startup_s": 11.2, "task_s": 3.1, "total_s": 14.3},
      "env": {"isaac_sim": "6.2.0-rc.14+...", "python": "3.12.x", "platform": "...",
              "git": "<commit>", "dirty": true},
      "metrics": {...}                        # task-specific, see the task's README
    }

`validate(doc)` returns a list of problems (empty when the document is valid). The same
rules are in `run_metrics.schema.json` (JSON Schema 2020-12) for tools outside the repo.
"""

from __future__ import annotations

from collections.abc import Mapping

SCHEMA_ID = "factory-twin.run/1"
TASKS = ("open", "coverage", "trajectory", "capture")
STATUSES = ("ok", "failed")

_REQUIRED: dict[str, type | tuple[type, ...]] = {
    "schema": str,
    "task": str,
    "scene": str,
    "started": str,
    "status": str,
    "timings": dict,
    "env": dict,
    "metrics": dict,
}
_TIMINGS = ("startup_s", "task_s", "total_s")


def validate(doc: Mapping[str, object]) -> list[str]:
    errors = []
    for key, kind in _REQUIRED.items():
        if key not in doc:
            errors.append(f"missing '{key}'")
        elif not isinstance(doc[key], kind):
            errors.append(f"'{key}' must be {kind.__name__}")
    if errors:
        return errors
    if doc["schema"] != SCHEMA_ID:
        errors.append(f"schema is {doc['schema']!r}, expected {SCHEMA_ID!r}")
    if doc["task"] not in TASKS:
        errors.append(f"unknown task {doc['task']!r}")
    if doc["status"] not in STATUSES:
        errors.append(f"unknown status {doc['status']!r}")
    for key in _TIMINGS:
        value = doc["timings"].get(key)
        if not isinstance(value, int | float) or isinstance(value, bool) or value < 0:
            errors.append(f"timings.{key} must be a non-negative number")
    for key in ("isaac_sim", "git"):
        if key not in doc["env"]:
            errors.append(f"missing 'env.{key}'")
    return errors
