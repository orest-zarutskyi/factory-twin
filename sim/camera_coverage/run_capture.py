"""E2: synchronized RGB, depth and RTX lidar capture in the cell; timing and geometry checks.

    <ISAAC_SIM_ROOT>\\python.bat -m sim.camera_coverage.run_capture [--scene ...] [--frames 120]

One process, one clock: the timeline plays, Kit renders every app frame, and on each frame
the script reads
- the depth camera (`cam_ws` from cameras.toml, half resolution): `rgb`,
  `distance_to_image_plane` and `ReferenceTime` annotators on one render product;
- the RTX lidar (default rotary OmniLidar: 128 channels, 10 Hz, world-frame Cartesian output):
  the `GenericModelOutput` annotator through `LidarSensor`; a scan is new when its end time
  changes.
Checks: see `multisensor.py`. Output: `metrics.json`, the last RGB frame, depth (16-bit PNG in
millimetres), the last lidar scan as PLY, lidar points drawn over the RGB frame.

APIs (Isaac Sim 6.2, found in exts/isaacsim.sensors.experimental.rtx and
standalone_examples/api/isaacsim.sensors.experimental.rtx/export_point_cloud.py):
`isaacsim.sensors.experimental.rtx.Lidar`, `LidarSensor(annotators=["generic-model-output"])`,
`parse_generic_model_output_data` (fields x, y, z, numElements, frameStart/frameEnd.timestampNs);
lidar attributes `omni:sensor:Core:elementsCoordsType = CARTESIAN`,
`omni:sensor:Core:outputFrameOfReference = WORLD`; the extension `isaacsim.sensors.rtx.nodes`.
"""

from __future__ import annotations

import argparse
import sys
import time
from collections.abc import Sequence
from datetime import datetime
from pathlib import Path

from pipeline.config import get_settings
from sim.camera_coverage import multisensor as ms
from sim.camera_coverage.coverage import load_config
from sim.camera_coverage.run_coverage import CONFIG, define_camera, put_robot_home
from sim.cobot_cell.paths import SCENE, search_paths
from sim.runner.kit import app_config
from sim.runner.metrics import resolve_out_dir, write_metrics

RUN_NAME = "sensor_capture"
LIDAR = "/World/Sensors/Lidar"
DEPTH_CAM = "/World/Sensors/DepthCam"
APP_DT = 1 / 60  # one Kit app frame of timeline time


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--scene", type=Path, default=SCENE)
    p.add_argument("--config", type=Path, default=CONFIG)
    p.add_argument("--camera", default=ms.DEPTH_CAMERA, help="camera name from the config")
    p.add_argument("--frames", type=int, default=120, help="app frames to record (60 per second)")
    p.add_argument("--out", help="output dir (default: <MEDIA_ROOT>/runs/sensor_capture/<ts>)")
    return p.parse_args(argv)


def find_camera(config, name: str):
    for cam_set in config.sets:
        for cam in cam_set.cameras:
            if cam.name == name:
                return cam
    raise KeyError(f"camera {name!r} not in the config")


def run(simulation_app, settings, args: argparse.Namespace, out_dir: Path) -> dict[str, object]:
    """Everything after SimulationApp started; also called by the J1 runner."""
    import numpy as np
    import omni.replicator.core as rep
    import omni.timeline
    from isaacsim.core.experimental.utils.app import enable_extension
    from isaacsim.core.simulation_manager import SimulationManager
    from PIL import Image, ImageDraw

    from sim.runner.kit_stage import open_scene

    enable_extension("isaacsim.sensors.rtx.nodes")
    from isaacsim.sensors.experimental.rtx import (
        Lidar,
        LidarSensor,
        parse_generic_model_output_data,
    )

    out_dir.mkdir(parents=True, exist_ok=True)
    stage, open_s = open_scene(simulation_app, args.scene, search_paths(settings.ar_search_path))
    SimulationManager.setup_simulation(dt=1 / 120)
    SimulationManager.initialize_physics()
    robot_pose = put_robot_home(stage)

    cam = ms.depth_camera(find_camera(load_config(args.config), args.camera))
    define_camera(stage, DEPTH_CAM, cam)
    rp = rep.create.render_product(DEPTH_CAM, (cam.width, cam.height))
    ann = {}
    for name in ("rgb", "distance_to_image_plane", "ReferenceTime"):
        ann[name] = rep.AnnotatorRegistry.get_annotator(name)
        ann[name].attach(rp)

    lidar = Lidar(
        LIDAR,
        attributes={
            "omni:sensor:Core:elementsCoordsType": "CARTESIAN",
            "omni:sensor:Core:outputFrameOfReference": "WORLD",
        },
        positions=np.array([ms.LIDAR_POSITION]),
        orientations=np.array(
            [ms.tilt_quaternion(ms.LIDAR_POSITION, ms.LIDAR_TARGET, ms.LIDAR_TILT_DEG)]
        ),
    )
    sensor = LidarSensor(lidar, annotators=["generic-model-output"])
    lidar_attrs = {
        a.GetName().removeprefix("omni:sensor:"): a.Get()
        for a in stage.GetPrimAtPath(LIDAR).GetAttributes()
        if a.GetName()
        in (
            "omni:sensor:tickRate",
            "omni:sensor:Core:scanRateBaseHz",
            "omni:sensor:Core:numberOfChannels",
            "omni:sensor:Core:patternFiringRateHz",
        )
    }

    # The cell's stage has a short time range and would loop the timeline back to 0.
    timeline = omni.timeline.get_timeline_interface()
    timeline.set_end_time(1.0e6)
    timeline.set_looping(False)
    timeline.play()

    frames: list[ms.Frame] = []
    scans: list[ms.Scan] = []
    last_end = None
    last_points = None
    step_ms = []
    for _ in range(args.frames):
        t0 = time.perf_counter()
        simulation_app.update()
        step_ms.append(1000 * (time.perf_counter() - t0))
        sim_s = timeline.get_current_time()
        ref = ann["ReferenceTime"].get_data()
        den = ref.get("referenceTimeDenominator", 0) if ref else 0
        ref_s = ref["referenceTimeNumerator"] / den if den else None
        frames.append(ms.Frame(sim_s, ref_s))
        data, _ = sensor.get_data("generic-model-output")
        if data is None or not len(data):
            continue
        gmo = parse_generic_model_output_data(data)
        if not gmo.numElements:
            continue
        end_ns = gmo.frameEnd.timestampNs
        if end_ns == last_end:
            continue
        last_end = end_ns
        scans.append(
            ms.Scan(sim_s, gmo.frameStart.timestampNs / 1e9, end_ns / 1e9, gmo.numElements)
        )
        last_points = np.column_stack([np.asarray(gmo.x), np.asarray(gmo.y), np.asarray(gmo.z)])
    timeline.pause()

    rgb = np.asarray(ann["rgb"].get_data())[:, :, :3].copy()
    depth = np.asarray(ann["distance_to_image_plane"].get_data()).astype(np.float64)
    if last_points is None:
        raise RuntimeError("the lidar returned no scan")
    # the first scan starts before the sensor's first full rotation: judge the last one
    points = last_points.astype(np.float64).tolist()
    geometry = ms.lidar_vs_depth(points, cam, lambda u, v: float(depth[v, u]))
    floor = ms.floor_points(points)

    Image.fromarray(rgb).save(out_dir / "rgb.png")
    mm = np.where(np.isfinite(depth), np.clip(depth * 1000, 0, 65535), 0).astype(np.uint16)
    Image.fromarray(mm).save(out_dir / "depth_mm.png")
    ms.write_ply(out_dir / "lidar_last_scan.ply", points)
    overlay = Image.fromarray(rgb)
    draw = ImageDraw.Draw(overlay)
    for p in points:
        uv = cam.pixel(p)
        if uv and 0 <= uv[0] < cam.width and 0 <= uv[1] < cam.height:
            r = float(np.linalg.norm(np.subtract(p, ms.LIDAR_POSITION)))
            draw.ellipse((uv[0] - 1, uv[1] - 1, uv[0] + 1, uv[1] + 1), fill=ms.range_color(r))
    overlay.save(out_dir / "lidar_over_rgb.png")
    for a in ann.values():
        a.detach()

    metrics: dict[str, object] = {
        "task": "capture",
        "scene": str(args.scene),
        "open_s": round(open_s, 3),
        "robot_pose": robot_pose,
        "camera": {
            "name": cam.name,
            "position": list(cam.position),
            "target": list(cam.target),
            "hfov_deg": cam.hfov_deg,
            "resolution": [cam.width, cam.height],
        },
        "lidar": {
            "position": list(ms.LIDAR_POSITION),
            "target": list(ms.LIDAR_TARGET),
            "tilt_deg": ms.LIDAR_TILT_DEG,
            **lidar_attrs,
        },
        "frames": args.frames,
        "camera_timing": ms.camera_timing(frames, APP_DT),
        "camera_offset_frames": [
            None if f.ref_s is None else round((f.ref_s - f.sim_s) / APP_DT, 2) for f in frames
        ],
        "lidar_timing": ms.lidar_timing(scans),
        "pairing": ms.pair(frames, scans),
        "lidar_vs_depth": geometry,
        "floor": floor,
        "step_ms": {
            "p50": round(ms.percentile(step_ms[10:], 50), 2),
            "p95": round(ms.percentile(step_ms[10:], 95), 2),
        },
        "files": {
            n: str(out_dir / n)
            for n in ("rgb.png", "depth_mm.png", "lidar_last_scan.ply", "lidar_over_rgb.png")
        },
    }
    print(
        f"[capture] {metrics['lidar_timing']['scans']} scans, "
        f"{metrics['lidar_timing']['points_median']} points/scan; camera offset max "
        f"{metrics['camera_timing']['max_abs_offset_ms']} ms; lidar vs depth median "
        f"{geometry['median_abs_err_m']} m, {geometry['agree_pct']}% within {ms.AGREE_M} m",
        flush=True,
    )
    return metrics


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    settings = get_settings()
    media_root = None if args.out else settings.require("media_root").media_root
    out_dir = Path(resolve_out_dir(args.out, media_root, RUN_NAME, datetime.now()))

    from isaacsim import SimulationApp

    simulation_app = SimulationApp(app_config(settings))
    try:
        metrics = run(simulation_app, settings, args, out_dir)
        write_metrics(out_dir, metrics)
    finally:
        simulation_app.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
