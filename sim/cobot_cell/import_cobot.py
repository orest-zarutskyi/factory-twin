"""Import the UR10e URDF into USD with the Isaac Sim URDF importer (D2).

    <ISAAC_SIM_ROOT>\\python.bat -m sim.cobot_cell.import_cobot [--urdf <file>] [--out-dir <dir>]

Input: the URDF expanded from xacro by `sim.cobot_cell.xacro_urdf` (default
`USD_ROOT/converted/ur10e/ur10e.urdf`); `package://ur_description` resolves to
`USD_ROOT/cad_raw/ur_description`. Output: `USD_ROOT/converted/ur10e/` (the importer's
asset structure), referenced from the cell as `@converted/ur10e/ur10e.usd@`.

API (Isaac Sim 6.2, `exts/isaacsim.asset.importer.urdf/config/python_api.md`):
`URDFImporter(URDFImporterConfig(...)).import_urdf() -> str`.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from collections.abc import Sequence
from pathlib import Path

from pipeline.config import get_settings
from sim.runner.kit import app_config

# Position drives per joint group (Nm/rad, Nm*s/rad); tuned in D2, see sim/cobot_cell/README.md.
DRIVES = {
    "shoulder_pan_joint|shoulder_lift_joint|elbow_joint": (1.0e4, 1.0e3),
    "wrist_1_joint|wrist_2_joint|wrist_3_joint": (2.0e3, 2.0e2),
}


def drive_overrides(drives: dict[str, tuple[float, float]]) -> tuple[dict, dict]:
    """{pattern: (k, d)} -> ({pattern: k}, {pattern: d}) as the importer config expects."""
    return {p: kd[0] for p, kd in drives.items()}, {p: kd[1] for p, kd in drives.items()}


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--urdf", type=Path)
    p.add_argument("--out-dir", type=Path)
    p.add_argument("--collision", default="Convex Hull")
    return p.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    settings = get_settings().require("usd_root")
    urdf = args.urdf or settings.usd_root / "converted" / "ur10e" / "ur10e.urdf"
    out_dir = args.out_dir or urdf.parent
    package_dir = settings.usd_root / "cad_raw" / "ur_description"
    if not urdf.is_file():
        raise FileNotFoundError(
            f"{urdf} (expand the xacro first: python -m sim.cobot_cell.xacro_urdf)"
        )

    from isaacsim import SimulationApp

    simulation_app = SimulationApp(app_config(settings))
    from isaacsim.core.experimental.utils.app import enable_extension

    enable_extension("isaacsim.asset.importer.urdf")
    simulation_app.update()
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

    stiffness, damping = drive_overrides(DRIVES)
    config = URDFImporterConfig(
        urdf_path=str(urdf),
        usd_path=str(out_dir),
        collision_type=args.collision,
        ros_package_paths=[{"name": "ur_description", "path": str(package_dir)}],
        fix_base=True,
        joint_drive_type="force",
        joint_target_type="position",
        override_joint_stiffness=stiffness,
        override_joint_damping=damping,
    )
    t0 = time.perf_counter()
    usd = URDFImporter(config).import_urdf()
    elapsed = time.perf_counter() - t0
    report = {"urdf": str(urdf), "usd": usd, "import_s": round(elapsed, 2), "drives": DRIVES}
    (Path(out_dir) / "import_report.json").write_text(
        json.dumps(report, indent=2), encoding="utf-8"
    )
    print(f"[import_cobot] {usd} in {elapsed:.1f} s", flush=True)
    simulation_app.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
