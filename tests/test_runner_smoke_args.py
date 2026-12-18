import pytest

from sim.runner.smoke import parse_args


def test_defaults_are_headless_300_frames():
    args = parse_args([])
    assert not args.gui
    assert args.frames == 300
    assert args.warmup == 10
    assert args.physics_dt == pytest.approx(1 / 60)
    assert args.out is None


def test_gui_and_out():
    args = parse_args(["--gui", "--frames", "10", "--out", "x"])
    assert args.gui and args.frames == 10 and args.out == "x"


@pytest.mark.parametrize("argv", [["--frames", "0"], ["--warmup", "-1"]])
def test_rejects_bad_counts(argv):
    with pytest.raises(SystemExit):
        parse_args(argv)
