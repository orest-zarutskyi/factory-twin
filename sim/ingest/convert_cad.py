"""A1: convert a CAD file (STEP, IGES, Inventor, ...) to USD headless and record metrics.

Run with Isaac Sim's Python:

    <ISAAC_SIM_ROOT>\\python.bat -m sim.ingest.convert_cad <cad-file> --name <asset>

Output: ``<USD_ROOT>/converted/<name>/<name>.usd`` plus ``metrics.json`` next to it
(conversion time, converter options, and ``pipeline.ingest.usd_stats`` of the result).

Units and up axis are left as the CAD file defines them on purpose: normalizing them is A2.

APIs (Isaac Sim 6.2, ``extscache/omni.kit.converter.hoops_core-512.2.1``, see its
``docs/SKILL.md`` and ``config/python_api.md``): ``HoopsOptions``, ``get_instance()``,
``HoopsCoreConverter.create_converter_task(input, output, options.toArgs())`` (async,
returns ``(output_url, ConverterStatus)``). The extension is enabled with
``isaacsim.core.experimental.utils.app.enable_extension``.
"""

from __future__ import annotations

import argparse
import asyncio
import re
import sys
import time
from collections.abc import Sequence
from datetime import datetime
from pathlib import Path

from pipeline.config import get_settings
from sim.runner.kit import app_config
from sim.runner.metrics import write_metrics

TESS_LODS = {0: "extra_low", 1: "low", 2: "medium", 3: "high", 4: "extra_high"}


def asset_name(cad_path: Path) -> str:
    """ASCII snake_case name derived from the CAD file name (``TRANSFORMADOR (STEP).stp``
    -> ``transformador_step``)."""
    stem = cad_path.stem.lower()
    name = re.sub(r"[^a-z0-9]+", "_", stem).strip("_")
    if not name:
        raise ValueError(f"cannot derive an ASCII asset name from {cad_path.name!r}; pass --name")
    return name


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Convert a CAD file to USD (A1).")
    p.add_argument("cad", type=Path, help="input CAD file")
    p.add_argument("--name", help="asset name (default: derived from the file name)")
    p.add_argument("--out-dir", type=Path, help="default: <USD_ROOT>/converted/<name>")
    p.add_argument("--tess-lod", type=int, default=2, choices=sorted(TESS_LODS))
    p.add_argument(
        "--no-instancing", action="store_true", help="flatten repeated parts (no references)"
    )
    args = p.parse_args(argv)
    if args.name is not None and not re.fullmatch(r"[a-z0-9_]+", args.name):
        p.error("--name must be lowercase ASCII snake_case")
    return args


async def _convert(cad: Path, usd: Path, tess_lod: int, instancing: bool) -> tuple[dict, float]:
    import omni.converter.hoops as hoops
    from omni.kit.converter.hoops_core import HoopsOptions, get_instance

    converter = get_instance()
    if converter is None:
        raise RuntimeError("omni.kit.converter.hoops_core is not loaded")
    options = HoopsOptions()
    options.instancingStyle = (
        hoops.InstancingStyle.eInstanceableReference if instancing else hoops.InstancingStyle.eNone
    )
    options.compositionStyle = hoops.CompositionStyle.eNone  # one monolithic layer
    options.filterStyle = hoops.FilterStyle.eOmit  # skip hidden CAD entities
    options.tessLOD = tess_lod
    options.useMaterials = True
    args = options.toArgs()

    t0 = time.perf_counter()
    output_url, status = await converter.create_converter_task(str(cad), str(usd), args)
    convert_s = time.perf_counter() - t0
    if status.error_code != 0 or not output_url:
        raise RuntimeError(f"conversion failed ({status.error_code}): {status.error_msg}")
    return args, convert_s


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    cad = args.cad.resolve()
    if not cad.is_file():
        raise FileNotFoundError(cad)
    name = args.name or asset_name(cad)
    settings = get_settings()
    out_dir = args.out_dir or settings.require("usd_root").usd_root / "converted" / name
    out_dir.mkdir(parents=True, exist_ok=True)
    usd = out_dir / f"{name}.usd"

    t0 = time.perf_counter()
    from isaacsim import SimulationApp

    simulation_app = SimulationApp(app_config(settings))
    startup_s = time.perf_counter() - t0

    # In Isaac Sim's Python, pxr is importable only after SimulationApp has started.
    import isaacsim.core.experimental.utils.app as app_utils

    from pipeline.ingest.usd_stats import stage_stats

    if not app_utils.enable_extension("omni.kit.converter.cad"):
        raise RuntimeError("could not enable omni.kit.converter.cad")
    simulation_app.update()

    converter_args, convert_s = asyncio.get_event_loop().run_until_complete(
        _convert(cad, usd, args.tess_lod, not args.no_instancing)
    )

    metrics = {
        "task": "A1",
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "source": {"path": str(cad), "size_mb": round(cad.stat().st_size / 2**20, 3)},
        "converter": {
            "extension": "omni.kit.converter.hoops_core",
            "tess_lod": TESS_LODS[args.tess_lod],
            "instancing": not args.no_instancing,
            "args": converter_args,
        },
        "kit_startup_s": round(startup_s, 3),
        "convert_s": round(convert_s, 3),
        "usd": stage_stats(usd),
    }
    path = write_metrics(out_dir, metrics)
    u = metrics["usd"]
    print(f"[convert_cad] {usd}", flush=True)
    print(
        f"[convert_cad] convert {metrics['convert_s']} s, open {u['open_s']} s, "
        f"{u['file_size_mb']} MB, prims {u['expanded']['prims']}, "
        f"meshes {u['authored']['meshes']}/{u['expanded']['meshes']} (unique/drawn), "
        f"tris {u['authored']['triangles']}/{u['expanded']['triangles']}, "
        f"up {u['up_axis']}, mpu {u['meters_per_unit']}",
        flush=True,
    )
    print(f"[convert_cad] metrics: {path}", flush=True)
    simulation_app.close()  # may terminate the process: everything is written above
    return 0


if __name__ == "__main__":
    sys.exit(main())
