import pytest

from sim.simready.physx_check import HeightMap, judge, parse_args


def plate_with_post():
    """1 m x 1 m plate at z = 1.0 on a 10 cm grid, a 0.5 m post at (0.5, 0.5), hole at (0.9, 0.9).
    The left half belongs to /Lid, the right half to /Tank."""
    heights, owners = [], []
    for i in range(11):
        heights.append([1.0] * 11)
        owners.append(["/Lid/Mesh" if i <= 5 else "/Tank/Mesh"] * 11)
    heights[5][5] = 1.5
    heights[9][9] = None
    return HeightMap(0.0, 0.0, 0.1, heights, owners)


def test_highest_under_sees_the_post_inside_the_disc():
    hmap = plate_with_post()
    assert hmap.highest_under(0.2, 0.2, 0.15) == 1.0
    assert hmap.highest_under(0.4, 0.5, 0.15) == 1.5
    assert hmap.highest_under(5.0, 5.0, 0.15) is None


def test_flat_spots_avoid_posts_holes_and_other_parts():
    hmap = plate_with_post()
    spots = hmap.flat_spots((0.0, 0.0), (1.0, 1.0), 0.15, count=50)
    assert spots
    for x, y in spots:
        assert (x - 0.5) ** 2 + (y - 0.5) ** 2 > 0.15**2  # away from the post
        assert (x - 0.9) ** 2 + (y - 0.9) ** 2 > 0.15**2  # away from the hole
    lid_only = hmap.flat_spots((0.0, 0.0), (1.0, 1.0), 0.15, owners=["/Lid"], count=50)
    assert lid_only and all(x <= 0.4 + 1e-9 for x, _ in lid_only)


def test_flat_spots_are_spread_out_and_start_near_the_centre():
    hmap = plate_with_post()
    a, b, c = hmap.flat_spots((0.0, 0.0), (1.0, 1.0), 0.15)
    assert (a[0] - 0.5) ** 2 + (a[1] - 0.5) ** 2 < 0.3**2
    assert (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 > 0.5**2
    assert c not in (a, b)


def test_no_flat_spot_returns_empty():
    hmap = HeightMap(0.0, 0.0, 0.1, [[1.0, 1.1], [1.2, 1.3]])
    assert hmap.flat_spots((0.0, 0.0), (0.1, 0.1), 0.15) == []


def test_judge():
    resting = judge((0.0, 0.0), (0.003, 0.0, 1.015), 1.0, moved_last_s=0.0)
    assert resting["rests_on_surface"] and resting["gap_mm"] == pytest.approx(0.0, abs=1e-6)
    assert resting["drift_mm"] == 3.0
    fell_through = judge((0.0, 0.0), (0.0, 0.0, 0.8), 1.0, moved_last_s=0.0)
    assert not fell_through["rests_on_surface"]
    still_moving = judge((0.0, 0.0), (0.0, 0.0, 1.015), 1.0, moved_last_s=0.01)
    assert not still_moving["rests_on_surface"]
    assert judge((0, 0), (0, 0, 1), None, 0.0)["rests_on_surface"] is False


def test_parse_args(tmp_path):
    args = parse_args([str(tmp_path / "a.usd")])
    assert args.label == "lid" and args.dt == pytest.approx(1 / 120)
    with pytest.raises(SystemExit):
        parse_args([str(tmp_path / "a.usd"), "--seconds", "0"])
