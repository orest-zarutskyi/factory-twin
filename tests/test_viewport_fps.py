import math

import pytest

from sim.runner.viewport_fps import frame_view, parse_args


def test_frame_view_targets_center_and_fits_sphere():
    v = frame_view([0, 0, 0], [2, 2, 2], fov_deg=40)
    assert v["target"] == [1, 1, 1]
    radius = math.sqrt(3)
    dist = math.dist(v["eye"], v["target"])
    assert dist == pytest.approx(radius / math.sin(math.radians(20)))
    near, far = v["clipping_range"]
    assert 0 < near < dist - radius and far > dist + radius


def test_frame_view_is_scale_invariant():
    mm = frame_view([0, 0, 0], [165, 99, 178])
    m = frame_view([0, 0, 0], [1.65, 0.99, 1.78])
    assert [a / 100 for a in mm["eye"]] == pytest.approx(m["eye"])


def test_frame_view_rejects_empty_box():
    with pytest.raises(ValueError):
        frame_view([1, 1, 1], [1, 1, 1])


def test_parse_args():
    args = parse_args(["a.usd", "b.usd"])
    assert len(args.usd) == 2 and args.warmup == 120 and args.width == 1920
    with pytest.raises(SystemExit):
        parse_args(["a.usd", "--frames", "0"])
