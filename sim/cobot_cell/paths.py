"""Scene paths and search-path parsing. No `pxr` import: safe before Kit starts."""

from __future__ import annotations

import os
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
SCENE = REPO / "scenes" / "cell.usda"


def search_paths(value: str | None = None) -> list[str]:
    """Split a PXR_AR_DEFAULT_SEARCH_PATH value (os.pathsep-separated); env var by default."""
    value = os.environ.get("PXR_AR_DEFAULT_SEARCH_PATH", "") if value is None else value
    return [p for p in value.split(os.pathsep) if p]
