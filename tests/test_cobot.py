"""D2: URDF kinematics, joint trajectories, the pick-and-place plan and the xacro expander."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from sim.cobot_cell import pick_place
from sim.cobot_cell.kinematics import Chain, axis_rotation, ik_tool_down, matmul, rpy_matrix
from sim.cobot_cell.trajectory import (
    PEAK_ACC,
    PEAK_VEL,
    Trajectory,
    Waypoint,
    segment_duration,
    tracking_stats,
)
from sim.cobot_cell.xacro_urdf import PackageNotFound, _pairs, install_package_index, summarize

URDF = Path(__file__).parent / "fixtures" / "ur10e_kinematics.urdf"
UR10E_REACH = 0.6127 + 0.57155  # upper arm + forearm (m)


@pytest.fixture(scope="module")
def chain() -> Chain:
    return Chain.from_urdf(URDF.read_text(encoding="utf-8"), "base_link", "tool0")


def close(a, b, tol=1e-6) -> bool:
    return all(abs(x - y) < tol for x, y in zip(a, b, strict=True))


# --- kinematics -------------------------------------------------------------------------


def test_rotations_are_orthonormal():
    for m in (rpy_matrix((0, 0, 0), (0.3, -1.1, 2.0)), axis_rotation((0, 0, 1), 0.7)):
        r = [row[:3] for row in m[:3]]
        for i in range(3):
            for j in range(3):
                dot = sum(r[k][i] * r[k][j] for k in range(3))
                assert abs(dot - (1.0 if i == j else 0.0)) < 1e-12


def test_axis_rotation_about_z_matches_rpy_yaw():
    assert all(
        close(a, b)
        for a, b in zip(
            axis_rotation((0, 0, 1), 0.4), rpy_matrix((0, 0, 0), (0, 0, 0.4)), strict=True
        )
    )


def test_chain_joints(chain):
    assert [j.name for j in chain.actuated] == [
        "shoulder_pan_joint",
        "shoulder_lift_joint",
        "elbow_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint",
    ]
    assert chain.actuated[0].lower == pytest.approx(-2 * math.pi, abs=1e-3)


def test_zero_pose_is_the_stretched_arm(chain):
    # UR convention: at q = 0 the arm lies along -x of base_link_inertia, which is base_link
    # turned by 180 deg, so tool0 ends up on +x of base_link.
    x, y, z = chain.position([0.0] * 6)
    assert x == pytest.approx(UR10E_REACH, abs=1e-3)
    assert y == pytest.approx(0.17415 + 0.11655, abs=1e-3)  # wrist offsets
    assert z == pytest.approx(0.1807 - 0.11985, abs=1e-3)  # shoulder height - wrist 2 offset


def test_base_joint_turns_about_z(chain):
    q = [0.0, -1.2, 1.6, -1.97, -math.pi / 2, 0.0]
    p0 = chain.position(q)
    p1 = chain.position([0.5, *q[1:]])
    assert p1[2] == pytest.approx(p0[2])
    assert math.hypot(p1[0], p1[1]) == pytest.approx(math.hypot(p0[0], p0[1]))
    turned = math.atan2(p1[1], p1[0]) - math.atan2(p0[1], p0[0])
    assert turned == pytest.approx(0.5)


def test_fk_rejects_wrong_joint_count(chain):
    with pytest.raises(ValueError):
        chain.fk([0.0] * 5)


def test_missing_chain_raises():
    with pytest.raises(ValueError):
        Chain.from_urdf(URDF.read_text(encoding="utf-8"), "tool0", "base_link")


@pytest.mark.parametrize("target", [(-0.5, -0.7, 0.1), (-0.35, 0.65, 1.0), (0.6, 0.0, 0.6)])
def test_ik_reaches_target_with_tool_down(chain, target):
    seed = (math.atan2(target[1], target[0]), -1.2, 1.6)
    q = ik_tool_down(chain, target, seed)
    m = chain.fk(q)
    assert close((m[0][3], m[1][3], m[2][3]), target, 1e-4)
    assert close((m[0][2], m[1][2], m[2][2]), (0.0, 0.0, -1.0), 1e-6)  # tool z axis points down


def test_ik_out_of_reach_raises(chain):
    with pytest.raises((ValueError, ZeroDivisionError)):
        ik_tool_down(chain, (3.0, 0.0, 0.5))


def test_matmul_identity():
    m = rpy_matrix((1, 2, 3), (0.1, 0.2, 0.3))
    eye = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    assert matmul(m, eye) == m


# --- trajectory -------------------------------------------------------------------------

VMAX = (1.0, 2.0)
AMAX = (4.0, 4.0)


def test_segment_duration_velocity_and_acceleration_bound():
    # velocity-bound: |dq| = 1 at 1 rad/s -> 15/8 s
    assert segment_duration((0, 0), (1, 0), VMAX, (100, 100)) == pytest.approx(PEAK_VEL)
    # acceleration-bound: sqrt(PEAK_ACC * 1 / 0.1)
    assert segment_duration((0, 0), (1, 0), (100, 100), (0.1, 0.1)) == pytest.approx(
        math.sqrt(PEAK_ACC / 0.1)
    )


def test_trajectory_hits_waypoints_and_stays_within_limits():
    wps = [
        Waypoint("a", (0.0, 0.0), 0.2),
        Waypoint("b", (1.0, -2.0), 0.3),
        Waypoint("c", (0.5, 0.0)),
    ]
    traj = Trajectory.plan(wps, VMAX, AMAX, speed=0.8)
    assert traj.sample(0.0)[0] == [0.0, 0.0]
    seg = traj.segments[0]
    assert close(traj.sample(seg.t0 + seg.duration)[0], (1.0, -2.0))
    assert close(traj.sample(seg.t0 + seg.duration + 0.1)[0], (1.0, -2.0))  # holding
    assert close(traj.sample(traj.duration + 1.0)[0], (0.5, 0.0))
    dt = 1e-3
    prev = traj.sample(0.0)[1]
    for i in range(1, int(traj.duration / dt)):
        _, qd = traj.sample(i * dt)
        for k in range(2):
            assert abs(qd[k]) <= 0.8 * VMAX[k] + 1e-9
            assert abs(qd[k] - prev[k]) / dt <= 0.8 * 0.8 * AMAX[k] + 1e-2
        prev = qd


def test_trajectory_velocity_is_derivative_of_position():
    traj = Trajectory.plan([Waypoint("a", (0.0,)), Waypoint("b", (1.0,))], (1.0,), (4.0,))
    t, h = traj.duration / 3, 1e-6
    numeric = (traj.sample(t + h)[0][0] - traj.sample(t - h)[0][0]) / (2 * h)
    assert traj.sample(t)[1][0] == pytest.approx(numeric, rel=1e-5)


@pytest.mark.parametrize("speed", [0.0, 1.5])
def test_trajectory_rejects_bad_speed(speed):
    with pytest.raises(ValueError):
        Trajectory.plan([Waypoint("a", (0.0,)), Waypoint("b", (1.0,))], (1.0,), (1.0,), speed=speed)


def test_tracking_stats():
    stats = tracking_stats(["j"], [[0.0], [0.0], [0.0], [0.0]], [[0.1], [-0.1], [0.1], [-0.1]])
    assert stats["j"]["rms_rad"] == pytest.approx(0.1)
    assert stats["j"]["max_deg"] == pytest.approx(math.degrees(0.1))
    with pytest.raises(ValueError):
        tracking_stats(["j"], [], [])


# --- pick and place ---------------------------------------------------------------------


def test_nearest_turn():
    assert pick_place.nearest_turn(1.78, -2.4) == pytest.approx(1.78 - 2 * math.pi)
    assert pick_place.nearest_turn(-2.4, -3.45) == pytest.approx(-2.4)
    assert pick_place.nearest_turn(6.0, 6.0) == pytest.approx(6.0)


def test_pick_place_waypoints_reach_world_targets(chain):
    wps = pick_place.waypoints(chain)
    assert wps[0].name == wps[-1].name == "home"
    for wp, (name, world, _hold) in zip(wps[1:-1], pick_place.TARGETS, strict=True):
        assert wp.name == name
        assert close(chain.position(wp.q), pick_place.to_base(world), 1e-4)
        for q, joint in zip(wp.q, chain.actuated, strict=True):
            assert joint.lower <= q <= joint.upper
    base = [wp.q[0] for wp in wps]
    assert max(abs(b - a) for a, b in zip(base, base[1:], strict=False)) < math.pi  # no long swing


def test_pick_place_plan_fits_in_a_clip(chain):
    traj = pick_place.plan(chain, speed=0.7)
    assert 8.0 < traj.duration < 14.0


# --- xacro ------------------------------------------------------------------------------


def test_pairs():
    assert _pairs(["a=1", "b=x=y"], "arg") == {"a": "1", "b": "x=y"}
    with pytest.raises(SystemExit):
        _pairs(["novalue"], "arg")


def test_package_index_stub(tmp_path):
    install_package_index({"pkg": tmp_path})
    from ament_index_python.packages import get_package_share_directory

    assert Path(get_package_share_directory("pkg")) == tmp_path.resolve()
    with pytest.raises(PackageNotFound):
        get_package_share_directory("other")


def test_summarize_fixture():
    s = summarize(URDF.read_text(encoding="utf-8"))
    assert s["robot"] == "ur10e_kinematics"
    assert s["joints"] == {"fixed": 6, "revolute": 6}
    assert len(s["actuated"]) == 6
    assert s["actuated"][0]["velocity"] == pytest.approx(2.0944, abs=1e-3)
    assert s["meshes"] == [] and s["ros2_control"] is False


def test_expand_tiny_xacro(tmp_path):
    pytest.importorskip("xacro")
    from sim.cobot_cell.xacro_urdf import expand

    (tmp_path / "pkg" / "urdf").mkdir(parents=True)
    (tmp_path / "pkg" / "urdf" / "part.xacro").write_text(
        '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">'
        '<xacro:macro name="arm_link" params="n"><link name="${n}"/></xacro:macro></robot>',
        encoding="utf-8",
    )
    top = tmp_path / "robot.urdf.xacro"
    top.write_text(
        '<robot name="tiny" xmlns:xacro="http://www.ros.org/wiki/xacro">'
        '<xacro:arg name="prefix" default="a_"/>'
        '<xacro:include filename="$(find pkg)/urdf/part.xacro"/>'
        '<xacro:arm_link n="$(arg prefix)base"/><xacro:arm_link n="$(arg prefix)tool"/>'
        '<joint name="j" type="revolute"><parent link="$(arg prefix)base"/>'
        '<child link="$(arg prefix)tool"/><limit lower="-1" upper="1" effort="1" velocity="2"/>'
        "</joint></robot>",
        encoding="utf-8",
    )
    s = summarize(expand(top, {"pkg": tmp_path / "pkg"}, {"prefix": "b_"}))
    assert s["robot"] == "tiny" and s["links"] == 2
    assert s["actuated"] == [
        {
            "name": "j",
            "type": "revolute",
            "lower": -1.0,
            "upper": 1.0,
            "effort": 1.0,
            "velocity": 2.0,
        }
    ]
