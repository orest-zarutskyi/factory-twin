"""E1: camera model, coverage statistics, config and heatmap PNG (pure, no Kit)."""

from __future__ import annotations

import math
import struct
import zlib
from pathlib import Path

import pytest

from sim.camera_coverage.coverage import (
    COLORS,
    OUTSIDE,
    SEEN_LOW_RES,
    Camera,
    Sample,
    evaluate,
    grid,
    heatmap_rgb,
    load_config,
    write_png,
    zone_stats,
)
from sim.camera_coverage.run_coverage import CONFIG, parse_args
from sim.cobot_cell.cell import Zone

DOWN = Camera("down", (0.0, 0.0, 3.0), (0.0, 0.0, 0.0), width=1000, height=1000, hfov_deg=90.0)
UP = (0.0, 0.0, 1.0)


def always(_origin, _point) -> bool:
    return True


def test_camera_projection_and_fov():
    assert DOWN.pixel((0.0, 0.0, 0.0)) == pytest.approx((500.0, 500.0))
    assert DOWN.vfov_deg == pytest.approx(90.0)
    # 90 deg FOV at 3 m: the image spans +-3 m
    assert DOWN.in_view((2.9, 0.0, 0.0)) and not DOWN.in_view((3.1, 0.0, 0.0))
    assert DOWN.pixel((0.0, 0.0, 5.0)) is None  # behind the camera
    cam = Camera("far", (0.0, 0.0, 3.0), (0.0, 0.0, 0.0), range_m=2.0)
    assert not cam.in_view((0.0, 0.0, 0.0))  # out of range


def test_image_axes_follow_the_world():
    cam = Camera("c", (0.0, -5.0, 0.0), (0.0, 0.0, 0.0), width=100, height=100)
    u_right, _ = cam.pixel((1.0, 0.0, 0.0))  # looking along +y, +x is on the right
    _, v_up = cam.pixel((0.0, 0.0, 1.0))  # +z is up, image v grows downwards
    assert u_right > 50 and v_up < 50


def test_vfov_from_aspect():
    cam = Camera("c", (0, 0, 1), (0, 0, 0), width=1920, height=1080, hfov_deg=90.0)
    assert cam.vfov_deg == pytest.approx(math.degrees(2 * math.atan(1080 / 1920)))


def test_px_per_m_drops_with_distance_and_obliquity():
    head_on = DOWN.px_per_m((0.0, 0.0, 0.0), UP)
    assert head_on == pytest.approx(DOWN.f_px / 3.0)  # f_px = 500 for 1000 px at 90 deg
    side = DOWN.px_per_m((3.0, 0.0, 0.0), UP)
    r = math.hypot(3.0, 3.0)
    assert side == pytest.approx(DOWN.f_px * (3.0 / r) / r)
    assert DOWN.px_per_m((0.0, 0.0, 0.0), (0.0, 0.0, -1.0)) == 0.0  # back face


def test_grid_cell_centres():
    g = grid(0.0, 1.0, 0.0, 0.5, 0.25)
    assert len(g) == 8
    assert g[0] == (0, 0, 0.125, 0.125) and g[-1] == (3, 1, 0.875, 0.375)


def test_evaluate_and_zone_stats():
    a = Camera("a", (-1.0, 0.0, 3.0), (-1.0, 0.0, 0.0), width=100, height=100, hfov_deg=60.0)
    b = Camera("b", (1.0, 0.0, 3.0), (1.0, 0.0, 0.0), width=100, height=100, hfov_deg=60.0)
    samples = [Sample(i, 0, (x, 0.0, 0.0), UP, ("Z",)) for i, x in enumerate((-1.5, 0.0, 1.5, 9.0))]
    blocked = {(1.0, 0.0, 3.0)}  # camera b is blocked everywhere

    evaluate(samples, [a, b], lambda origin, _p: tuple(origin) not in blocked)
    assert [sorted(s.seen_by) for s in samples] == [["a"], ["a"], [], []]

    evaluate(samples, [a, b], always)
    assert [sorted(s.seen_by) for s in samples] == [["a"], ["a", "b"], ["b"], []]
    stats = zone_stats(samples, ["Z", "Empty"], [a, b], min_px_per_m=0.0)
    assert stats["Z"]["covered_pct"] == 75.0
    assert stats["Z"]["redundant_pct"] == 25.0
    assert stats["Z"]["per_camera_pct"] == {"a": 50.0, "b": 50.0}
    assert stats["Empty"] == {"samples": 0}
    strict = zone_stats(samples, ["Z"], [a, b], min_px_per_m=1e6)
    assert strict["Z"]["covered_at_res_pct"] == 0.0 and strict["Z"]["covered_pct"] == 75.0


def test_zone_contains_matches_cell_zones():
    z = Zone("W", "workstation", (-0.8, -2.4), (0.8, -1.6), 0.9)
    assert z.contains(0.0, -2.0) and not z.contains(0.0, 0.0)


def test_project_config_loads():
    config = load_config(CONFIG)
    names = [s.name for s in config.sets]
    assert names == ["baseline_2", "proposed_4"]
    base, proposed = config.sets
    assert {c.name for c in base.cameras} < {c.name for c in proposed.cameras}
    for s in config.sets:
        for c in s.cameras:
            x0, x1, y0, y1 = config.floor
            assert x0 <= c.position[0] <= x1 and y0 <= c.position[1] <= y1
            assert c.position[2] > 2.0  # mounted above head height
    assert config.min_px_per_m == 100.0 and config.step_m == 0.05


def test_config_rejects_duplicate_names(tmp_path):
    path = tmp_path / "c.toml"
    path.write_text(
        '[[sets]]\nname = "s"\n'
        '[[sets.cameras]]\nname = "x"\nposition = [0, 0, 3]\ntarget = [0, 0, 0]\n'
        '[[sets.cameras]]\nname = "x"\nposition = [1, 0, 3]\ntarget = [0, 0, 0]\n',
        encoding="utf-8",
    )
    with pytest.raises(ValueError):
        load_config(path)


def test_camera_set_lookup():
    config = load_config(CONFIG)
    assert config.camera_set("baseline_2").name == "baseline_2"
    with pytest.raises(KeyError):
        config.camera_set("nope")


def read_png(path: Path) -> tuple[int, int, list[bytes]]:
    data = path.read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    w, h = struct.unpack(">II", data[16:24])
    idat = data[data.index(b"IDAT") + 4 : data.index(b"IEND") - 8]
    raw = zlib.decompress(idat)
    stride = 1 + 3 * w
    return w, h, [raw[r * stride + 1 : (r + 1) * stride] for r in range(h)]


def test_heatmap_and_png(tmp_path):
    seen_twice = Sample(0, 0, (0, 0, 0), UP, ("Z",), {"a": 500.0, "b": 500.0})
    low_res = Sample(1, 0, (0, 0, 0), UP, ("Z",), {"a": 10.0})
    unseen = Sample(0, 1, (0, 0, 0), UP, ("Z",))
    outside = Sample(1, 1, (0, 0, 0), UP, ())
    img = heatmap_rgb([seen_twice, low_res, unseen, outside], 2, 2, 100.0, scale=1)
    # row 0 of the image is the top (+y): grid j = 1
    assert img == [[COLORS[0], OUTSIDE], [COLORS[2], SEEN_LOW_RES]]
    w, h, rows = read_png(write_png(tmp_path / "h.png", img))
    assert (w, h) == (2, 2)
    assert rows[1] == bytes(COLORS[2] + SEEN_LOW_RES)


def test_run_coverage_args():
    args = parse_args(["--sets", "baseline_2", "--step", "0.1"])
    assert args.sets == ["baseline_2"] and args.step == 0.1 and not args.views
