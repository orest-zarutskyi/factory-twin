"""E2: timing and geometry checks of the synchronized RGB-D + lidar capture (pure parts)."""

from __future__ import annotations

import math

import pytest

from sim.camera_coverage import multisensor as ms
from sim.camera_coverage.coverage import Camera
from sim.camera_coverage.run_capture import find_camera, parse_args

DT = 1 / 60


def frames(offsets):
    return [ms.Frame(i * DT, None if o is None else i * DT + o * DT) for i, o in enumerate(offsets)]


def test_camera_timing_settles_after_a_warm_up_frame():
    t = ms.camera_timing(frames([None, None, 0, 0, 1, 0, 0, 0]), DT)
    assert t["stamped"] == 6 and t["exact"] == 5
    assert t["max_offset_frames"] == 1.0
    assert t["max_abs_offset_ms"] == pytest.approx(16.667, abs=1e-3)
    assert t["settled_after_frame"] == 5 and t["monotonic_after_settle"]


def test_camera_timing_all_exact():
    t = ms.camera_timing(frames([0] * 10), DT)
    assert t["settled_after_frame"] == 0 and t["exact"] == 10 and t["max_abs_offset_ms"] == 0


def scans(ends, received_lag=0.0):
    return [ms.Scan(e + received_lag, e - 0.1, e, 1000 + i) for i, e in enumerate(ends)]


def test_lidar_timing_period_and_latency():
    t = ms.lidar_timing(scans([0.1, 0.2, 0.3, 0.4], received_lag=DT))
    assert t["scans"] == 4 and t["period_ms_median"] == pytest.approx(100.0)
    assert t["period_ms_max_dev"] == pytest.approx(0.0, abs=1e-6)
    assert t["latency_ms_max"] == pytest.approx(16.667, abs=1e-3)
    assert ms.lidar_timing([])["period_ms_median"] is None


def test_every_frame_has_a_scan_within_half_a_period():
    p = ms.pair(frames([0] * 30), scans([0.1, 0.2, 0.3, 0.4, 0.5]))
    assert p["pairs"] == 30 and p["within_half_period"] == 27  # frames 0-2 come before 0.05 s
    assert p["max_gap_ms"] == pytest.approx(100.0)  # frame 0 at t=0, first scan ends at 0.1
    p = ms.pair(frames([0] * 30)[6:], scans([0.1, 0.2, 0.3, 0.4, 0.5]))
    assert p["max_gap_ms"] <= 50.0 + 1e-6


CAM = Camera("c", (0.0, 0.0, 2.0), (0.0, 0.0, 0.0), width=64, height=48, hfov_deg=90.0)


def test_lidar_vs_depth_agree_occluded_conflict():
    # camera looks straight down from 2 m at a floor: depth to the image plane is 2 m everywhere
    floor = [(x * 0.1, y * 0.1, 0.0) for x in range(-5, 6) for y in range(-5, 6)]
    hidden = [(0.05, 0.05, -0.5)]  # below the floor: the camera cannot see it
    ghost = [(0.0, 0.1, 1.0)]  # 1 m above the floor where the camera sees empty space
    r = ms.lidar_vs_depth(floor + hidden + ghost, CAM, lambda u, v: 2.0)
    assert r["points_in_view"] == len(floor) + 2
    assert r["median_abs_err_m"] == pytest.approx(0.0, abs=1e-9)
    n = r["points_in_view"]
    assert r["agree_pct"] == pytest.approx(100 * len(floor) / n, abs=0.01)
    assert r["occluded_pct"] == pytest.approx(100 / n, abs=0.01)
    assert r["conflict_pct"] == pytest.approx(100 / n, abs=0.01)


def test_lidar_vs_depth_skips_points_outside_the_image_and_missing_depth():
    far_side = [(10.0, 0.0, 0.0)]  # outside the 90 deg cone
    behind = [(0.0, 0.0, 3.0)]
    r = ms.lidar_vs_depth(far_side + behind, CAM, lambda u, v: 2.0)
    assert r["points_in_view"] == 0 and r["agree_pct"] is None
    r = ms.lidar_vs_depth([(0.0, 0.0, 0.0)], CAM, lambda u, v: math.inf)
    assert r["points_in_view"] == 0


def test_tilt_quaternion_dips_towards_the_target():
    q = ms.tilt_quaternion(ms.LIDAR_POSITION, ms.LIDAR_TARGET, ms.LIDAR_TILT_DEG)
    assert sum(c * c for c in q) == pytest.approx(1.0)
    a = math.atan2(
        ms.LIDAR_TARGET[1] - ms.LIDAR_POSITION[1], ms.LIDAR_TARGET[0] - ms.LIDAR_POSITION[0]
    )
    toward = ms.rotate(q, (math.cos(a), math.sin(a), 0.0))
    away = ms.rotate(q, (-math.cos(a), -math.sin(a), 0.0))
    assert math.degrees(math.asin(toward[2])) == pytest.approx(-ms.LIDAR_TILT_DEG)
    assert math.degrees(math.asin(away[2])) == pytest.approx(ms.LIDAR_TILT_DEG)
    side = ms.rotate(q, (-math.sin(a), math.cos(a), 0.0))  # the tilt axis itself stays level
    assert side[2] == pytest.approx(0.0, abs=1e-12)


def test_lidar_sees_the_workstation_top():
    # the bottom of the +-15 deg fan, after the tilt, must reach the workstation top
    q = ms.tilt_quaternion(ms.LIDAR_POSITION, ms.LIDAR_TARGET, ms.LIDAR_TILT_DEG)
    a = math.atan2(
        ms.LIDAR_TARGET[1] - ms.LIDAR_POSITION[1], ms.LIDAR_TARGET[0] - ms.LIDAR_POSITION[0]
    )
    lowest = math.degrees(math.asin(ms.rotate(q, (math.cos(a), math.sin(a), 0.0))[2])) - 15
    top = (0.0, -2.0, 0.9)  # workstation centre
    d = [top[i] - ms.LIDAR_POSITION[i] for i in range(3)]
    elevation = math.degrees(math.atan2(d[2], math.hypot(d[0], d[1])))
    assert lowest < elevation < -ms.LIDAR_TILT_DEG + 15


def test_floor_points_and_ply(tmp_path):
    pts = [(0.0, 0.0, 0.001), (1.0, 0.0, -0.001), (0.0, 1.0, 0.5)]
    f = ms.floor_points(pts)
    assert f["points"] == 2 and abs(f["median_z_m"]) < 1e-3
    ply = ms.write_ply(tmp_path / "s.ply", pts).read_text(encoding="utf-8").splitlines()
    assert ply[0] == "ply" and "element vertex 3" in ply and ply[-1] == "0.0000 1.0000 0.5000"


def test_range_colors_and_depth_camera():
    assert ms.range_color(0) == (253, 231, 37) and ms.range_color(100) == (68, 1, 84)
    cam = ms.depth_camera(Camera("x", (0, 0, 1), (1, 0, 1)))
    assert (cam.width, cam.height) == (960, 540)
    assert cam.f_px == pytest.approx(480.0)


def test_capture_args_and_camera_lookup():
    from sim.camera_coverage.coverage import load_config
    from sim.camera_coverage.run_coverage import CONFIG

    args = parse_args([])
    assert args.camera == ms.DEPTH_CAMERA and args.frames == 120
    assert find_camera(load_config(CONFIG), "cam_ws").position == (-0.6, -2.9, 3.0)
    with pytest.raises(KeyError):
        find_camera(load_config(CONFIG), "nope")
