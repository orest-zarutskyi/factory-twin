"""R0.1: the video's shot list, captions, credits and ffmpeg commands (pure parts)."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from sim.release import video
from sim.release.make_video import parse_args


@pytest.mark.parametrize("model", ["placeholder", "cad"])
def test_video_length_fits_the_roadmap(model):
    shots = video.shot_list(model, trajectory_s=11.0, rms_deg=0.33)
    assert 60.0 <= video.total_seconds(shots) <= 90.0  # R0.1: a 60-90 s video
    assert [s.name for s in shots][0] == "title" and shots[-1].name == "end"
    assert all(s.kind in ("card", "frames") for s in shots)
    assert all(s.caption for s in shots if s.kind == "frames")


def test_caption_carries_the_measured_rms():
    side = next(s for s in video.shot_list("placeholder", 11.0, 0.3279) if s.name == "side")
    assert "0.33°" in side.caption
    side = next(s for s in video.shot_list("placeholder", 11.0, None) if s.name == "side")
    assert "None" not in side.caption


def test_unknown_model_rejected():
    with pytest.raises(ValueError):
        video.shot_list("other", 11.0, None)


def test_scenes_and_credits_per_model():
    assert video.SCENES["placeholder"].name == "cell_public.usda"
    assert video.SCENES["cad"].name == "cell.usda"
    assert all(p.is_file() for p in video.SCENES.values())
    cad, placeholder = video.credits("cad"), video.credits("placeholder")
    assert any("Patrick, GrabCAD" in line for line in cad)
    assert not any("GrabCAD" in line for line in placeholder)  # the public cut names no CAD source
    assert any("BSD-3" in line for line in cad) and any("BSD-3" in line for line in placeholder)


def test_orbit_eases_in_and_out():
    start, end = video.orbit_eye(0.0, 12.0), video.orbit_eye(12.0, 12.0)
    cx, cy, _ = video.ORBIT_CENTER
    for eye in (start, end, video.orbit_eye(6.0, 12.0)):
        assert math.hypot(eye[0] - cx, eye[1] - cy) == pytest.approx(video.ORBIT_RADIUS)
        assert eye[2] == video.ORBIT_HEIGHT
    sweep = math.degrees(
        math.atan2(end[1] - cy, end[0] - cx) - math.atan2(start[1] - cy, start[0] - cx)
    )
    assert sweep % 360 == pytest.approx(video.ORBIT_SWEEP_DEG)
    # eased: the first 1/30 s moves less than an average frame would
    first = math.dist(start, video.orbit_eye(1 / video.FPS, 12.0))
    average = math.radians(video.ORBIT_SWEEP_DEG) * video.ORBIT_RADIUS / (12.0 * video.FPS)
    assert first < 0.1 * average


def test_clip_commands_share_one_format(tmp_path):
    card = video.Shot("title", "card", 4.0)
    frames = video.Shot("hero", "frames", 11.0, "caption")
    a = video.clip_command("ffmpeg", card, tmp_path / "t.png", None, tmp_path / "a.mp4")
    b = video.clip_command(
        "ffmpeg", frames, tmp_path / "hero", tmp_path / "c.png", tmp_path / "b.mp4"
    )
    tail = ["-r", "30", "-c:v", "libx264", "-preset", "medium", "-crf", "18", "-pix_fmt", "yuv420p"]
    for cmd in (a, b):
        assert cmd[-len(tail) - 1 : -1] == tail  # same codec settings -> concat without re-encode
    assert "-loop" in a and str(tmp_path / "hero" / "%05d.png") in b
    assert "overlay=0:0" in b[b.index("-filter_complex") + 1]
    assert "fade=t=out:st=10.60" in b[b.index("-filter_complex") + 1]


def test_concat_list_quotes_posix_paths():
    text = video.concat_list([Path("C:/x/00_title.mp4"), Path("C:/x/01_orbit.mp4")])
    assert text == "file 'C:/x/00_title.mp4'\nfile 'C:/x/01_orbit.mp4'\n"
    cmd = video.concat_command("ffmpeg", Path("l.txt"), Path("o.mp4"))
    assert cmd[cmd.index("-c") + 1] == "copy"


def test_runner_card_matches_the_recorded_experiment():
    text = "\n".join(video.RUNNER_LINES)
    assert text.count(" FAIL ") == 5 and "21/26 checks pass" in text
    readme = (Path(video.__file__).parents[1] / "runner" / "README.md").read_text(encoding="utf-8")
    for value in ("85.12", "94.12", "90.06", "140.6", "406.3", "21/26"):
        assert value in readme


def test_make_video_args():
    args = parse_args([])
    assert args.model == "placeholder" and not args.keep_frames
    assert parse_args(["--model", "cad"]).model == "cad"
    with pytest.raises(SystemExit):
        parse_args(["--model", "other"])
