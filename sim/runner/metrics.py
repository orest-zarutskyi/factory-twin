"""Pure helpers for run metrics. No Kit imports: testable in the repo venv."""

from __future__ import annotations

import json
import statistics
from collections.abc import Mapping, Sequence
from datetime import datetime
from pathlib import Path


def summarize_ms(samples_s: Sequence[float]) -> dict[str, float | int]:
    """Summarize durations given in seconds as milliseconds.

    Returns count, mean, p50, p95, min and max. Percentiles use the inclusive method,
    so they always lie between min and max.
    """
    if not samples_s:
        raise ValueError("no samples to summarize")
    ms = [s * 1000.0 for s in samples_s]
    if len(ms) == 1:
        p50 = p95 = ms[0]
    else:
        cuts = statistics.quantiles(ms, n=100, method="inclusive")
        p50, p95 = cuts[49], cuts[94]
    return {
        "count": len(ms),
        "mean_ms": round(statistics.fmean(ms), 3),
        "p50_ms": round(p50, 3),
        "p95_ms": round(p95, 3),
        "min_ms": round(min(ms), 3),
        "max_ms": round(max(ms), 3),
    }


def resolve_out_dir(
    cli_out: str | None,
    media_root: Path | None,
    run_name: str,
    now: datetime,
) -> Path:
    """Pick the output directory for a run.

    An explicit ``--out`` wins. Otherwise ``<media_root>/runs/<run_name>/<timestamp>``.
    Fails loudly when neither is available.
    """
    if cli_out:
        return Path(cli_out)
    if media_root is None:
        raise ValueError("pass --out or set MEDIA_ROOT in .env (see .env.example)")
    return media_root / "runs" / run_name / now.strftime("%Y%m%d-%H%M%S")


def write_metrics(out_dir: Path, metrics: Mapping[str, object]) -> Path:
    """Write ``metrics.json`` into ``out_dir`` (created if missing) and return its path."""
    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / "metrics.json"
    path.write_text(json.dumps(metrics, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return path
