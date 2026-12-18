"""Open a scene inside a running Kit app with the repo's search paths. Kit imports are lazy.

Kit's OmniUsdResolver ignores PXR_AR_DEFAULT_SEARCH_PATH (see sim/cobot_cell/README.md, D1),
so search paths are registered through `omni.client.add_default_search_path`.
"""

from __future__ import annotations

import os
import time
from collections.abc import Sequence
from pathlib import Path


def open_scene(simulation_app, scene: Path, search_paths: Sequence[str]):
    """Register `search_paths`, open `scene`, wait until it has loaded. Returns (stage, seconds)."""
    import isaacsim.core.experimental.utils.stage as stage_utils
    import omni.client

    os.environ["PXR_AR_DEFAULT_SEARCH_PATH"] = os.pathsep.join(search_paths)
    for p in search_paths:
        omni.client.add_default_search_path(p)
    t0 = time.perf_counter()
    ok, stage = stage_utils.open_stage(str(Path(scene).resolve()))
    while stage_utils.is_stage_loading():
        simulation_app.update()
    if not ok or stage is None:
        raise RuntimeError(f"could not open {scene}")
    return stage, time.perf_counter() - t0
