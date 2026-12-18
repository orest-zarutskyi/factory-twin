import json
from datetime import datetime
from pathlib import Path

import pytest

from sim.runner.metrics import resolve_out_dir, summarize_ms, write_metrics

NOW = datetime(2026, 12, 18, 14, 30, 5)


def test_summarize_ms_converts_seconds_and_orders_percentiles():
    samples = [i / 1000.0 for i in range(1, 101)]  # 1..100 ms
    s = summarize_ms(samples)
    assert s["count"] == 100
    assert s["mean_ms"] == pytest.approx(50.5)
    assert s["min_ms"] == pytest.approx(1.0)
    assert s["max_ms"] == pytest.approx(100.0)
    assert s["min_ms"] <= s["p50_ms"] <= s["p95_ms"] <= s["max_ms"]
    assert s["p95_ms"] == pytest.approx(95.05)


def test_summarize_ms_single_sample():
    s = summarize_ms([0.016])
    assert s["p50_ms"] == s["p95_ms"] == s["mean_ms"] == pytest.approx(16.0)


def test_summarize_ms_rejects_empty():
    with pytest.raises(ValueError):
        summarize_ms([])


def test_resolve_out_dir_prefers_cli(tmp_path):
    assert resolve_out_dir(str(tmp_path), Path("X:/media"), "smoke", NOW) == tmp_path


def test_resolve_out_dir_from_media_root():
    out = resolve_out_dir(None, Path("X:/media"), "smoke", NOW)
    assert out == Path("X:/media") / "runs" / "smoke" / "20261218-143005"


def test_resolve_out_dir_fails_loudly():
    with pytest.raises(ValueError, match="MEDIA_ROOT"):
        resolve_out_dir(None, None, "smoke", NOW)


def test_write_metrics_creates_dir_and_valid_json(tmp_path):
    path = write_metrics(tmp_path / "a" / "b", {"frames": 300, "step": {"mean_ms": 1.5}})
    assert path.name == "metrics.json"
    assert json.loads(path.read_text(encoding="utf-8")) == {
        "frames": 300,
        "step": {"mean_ms": 1.5},
    }
