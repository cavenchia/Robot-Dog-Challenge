"""blind_cross.py: leg odometry integration and the FAST-LIO vs legs check (no ROS)."""

import math

import pytest

from lite3_obstacle_crossing.blind_cross import LegOdometry, cross_check, relative_motion


def drive(legs, t0, seconds, vx, vy=0.0, wz=0.0, hz=50.0):
    n = int(seconds * hz)
    for i in range(n + 1):
        legs.update(t0 + i / hz, vx, vy, wz)
    return t0 + n / hz


def test_straight_line():
    legs = LegOdometry()
    drive(legs, 0.0, 4.0, 0.25)
    x, y, yaw = legs.pose()
    assert x == pytest.approx(1.0, abs=1e-6) and y == pytest.approx(0.0) and yaw == 0.0


def test_turn_then_walk():
    legs = LegOdometry()
    t = drive(legs, 0.0, 1.0, 0.0, wz=math.pi / 2)        # 90 deg left on the spot
    drive(legs, t, 2.0, 0.5)
    x, y, yaw = legs.pose()
    assert yaw == pytest.approx(math.pi / 2, abs=1e-3)
    assert x == pytest.approx(0.0, abs=0.01) and y == pytest.approx(1.0, abs=0.01)


def test_gap_is_not_integrated():
    legs = LegOdometry(max_dt=0.5)
    legs.update(0.0, 1.0, 0.0, 0.0)
    legs.update(5.0, 1.0, 0.0, 0.0)          # stream dropped for 5 s: no 5 m jump
    assert legs.pose() == (0.0, 0.0, 0.0)
    assert legs.age(6.0) == pytest.approx(1.0)


def test_relative_motion_is_frame_free():
    # same body motion (1 m ahead) from two odometry frames rotated against each other
    a = relative_motion((0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
    b = relative_motion((5.0, 2.0, math.pi / 2), (5.0, 3.0, math.pi / 2))
    assert a == pytest.approx(b)


def test_check_agrees():
    r = cross_check((0, 0, 0), (1.05, 0.02, 0.01), (3, 3, 1.0),
                    (3 + math.cos(1.0), 3 + math.sin(1.0), 1.0))
    assert r['ok'] and r['diff_dist'] < 0.1


def test_check_catches_a_fastlio_jump():
    # legs walked 1.1 m straight; FAST-LIO says 2.3 m and 25 deg (trough crossing gone wrong)
    r = cross_check((0, 0, 0), (2.3, 0.4, math.radians(25)), (0, 0, 0), (1.1, 0.0, 0.0))
    assert not r['ok']
    assert r['diff_dist'] > 1.0 and r['diff_deg'] == pytest.approx(25.0, abs=0.1)


def test_check_catches_heading_only():
    r = cross_check((0, 0, 0), (1.0, 0, math.radians(15)), (0, 0, 0), (1.0, 0, 0))
    assert not r['ok'] and r['diff_dist'] == 0.0
