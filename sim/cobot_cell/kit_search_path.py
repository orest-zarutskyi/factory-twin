"""Kit startup script: add PXR_AR_DEFAULT_SEARCH_PATH from `.env` to Kit's resolver (D1).

Kit's Omniverse resolver ignores PXR_AR_DEFAULT_SEARCH_PATH; it takes search paths from
`omni.client`. To open `scenes/cell.usda` in the Isaac Sim GUI with `@simready/...@`
references resolved, start the app with this script:

    <ISAAC_SIM_ROOT>\\isaac-sim.bat --exec "<repo>\\sim\\cobot_cell\\kit_search_path.py"
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]


def main() -> list[str]:
    if str(REPO) not in sys.path:
        sys.path.insert(0, str(REPO))
    import omni.client

    from pipeline.config import get_settings
    from sim.cobot_cell.paths import search_paths

    paths = search_paths(get_settings().ar_search_path)
    for p in paths:
        omni.client.add_default_search_path(p)
    os.environ["PXR_AR_DEFAULT_SEARCH_PATH"] = os.pathsep.join(paths)
    print(f"[factory-twin] search paths: {paths}")
    return paths


main()
