"""The terrain climb speed profile (LITE3_CLIMB_PROFILE, off by default)."""
import math

from lite3_obstacle_crossing.climb_profile import ClimbProfile

D = math.radians
ENV = {'LITE3_CLIMB_BOOST': '0.35', 'LITE3_CLIMB_TRIGGER_DEG': '6', 'LITE3_CLIMB_HOLD_S': '1.5',
       'LITE3_CLIMB_SETTLE_DEG': '4', 'LITE3_CLIMB_SETTLE_S': '0.5',
       'LITE3_CLIMB_MAX_BOOST_S': '4', 'LITE3_CLIMB_CENTRE_M': '0.25',
       'LITE3_CLIMB_CENTRE_SPEED': '0.20'}


def test_level_walk_stays_at_plan_speed():
    p = ClimbProfile(0.20, 2.0, 0.0, env=ENV)
    assert all(p.speed(t * 0.05, t * 0.01, 0.0, 0.0) == 0.20 for t in range(100))
    assert p.boosts == 0


def test_nose_up_boosts_then_settles_back():
    p = ClimbProfile(0.20, 2.0, 0.0, env=ENV)
    assert p.speed(0.0, 0.0, 0.0, 0.0) == 0.20
    # front feet up a 20 cm step: nose up 15 deg (ROS pitch negative)
    assert p.speed(1.0, 0.5, 0.0, D(-15)) == 0.35
    # level again on top, but the hold time is not over
    assert p.speed(2.0, 0.8, 0.0, D(-1)) == 0.35
    # held 1.5 s and level for 0.5 s: back to the plan speed
    assert p.speed(2.6, 0.9, 0.0, D(-1)) == 0.20
    assert p.boosts == 1


def test_nose_down_does_not_boost_by_default():
    p = ClimbProfile(0.20, 2.0, 0.0, env=ENV)
    assert p.speed(1.0, 0.5, 0.0, D(15)) == 0.20


def test_no_boost_when_rolled_and_boost_cut_on_roll():
    p = ClimbProfile(0.20, 2.0, 0.0, env=ENV)
    assert p.speed(1.0, 0.5, D(14), D(-10)) == 0.20
    q = ClimbProfile(0.20, 2.0, 0.0, env=ENV)
    assert q.speed(1.0, 0.5, 0.0, D(-10)) == 0.35
    assert q.speed(1.2, 0.55, D(13), D(-10)) == 0.20


def test_boost_capped_and_retriggers_on_next_step():
    p = ClimbProfile(0.20, 3.0, 0.0, env=ENV)
    assert p.speed(1.0, 0.5, 0.0, D(-12)) == 0.35
    assert p.speed(5.1, 1.2, 0.0, D(-12)) == 0.20       # max 4 s
    assert p.speed(5.2, 1.25, 0.0, D(-12)) == 0.35      # still nose up: a new boost
    assert p.boosts == 2


def test_centring_speed_at_the_end():
    env = dict(ENV, LITE3_CLIMB_CENTRE_SPEED='0.15')
    p = ClimbProfile(0.20, 2.0, 0.0, env=env)
    assert p.speed(1.0, 1.70, 0.0, 0.0) == 0.20
    assert p.speed(1.1, 1.80, 0.0, 0.0) == 0.15


def test_doe_row_and_csv(tmp_path):
    from lite3_obstacle_crossing.climb_profile import write_row
    p = ClimbProfile(0.20, 2.0, 0.0, env=ENV)
    for k in range(40):
        t = k * 0.05
        pitch = D(-12) if 10 <= k < 20 else 0.0
        p.track(t, k * 0.02, 0.01, D(1), 0.0, pitch)
        p.speed(t, k * 0.02, 0.0, pitch)
    row = p.row(obstacle='terrain_troughs', outcome='ok')
    assert row['boosts'] == 1 and row['max_pitch_deg'] == 12.0 and row['boost_time_s'] > 0.5
    path = write_row(row, str(tmp_path / 'doe.csv'))
    write_row(row, path)
    assert open(path).read().count('terrain_troughs') == 2


def test_strike_reflex_on_slowdown():
    from lite3_obstacle_crossing.climb_profile import ClimbProfile
    p = ClimbProfile(0.20, 2.0, 0.0, 0.0, env={}, strike=True)
    t, a, dt = 0.0, 0.0, 0.05
    vs = []
    while t < 4.0:
        v = p.speed(t, a, 0.0, 0.0)
        vs.append((t, v))
        a += (v if t < 2.0 else 0.02 * v) * dt      # a foot catches at t=2
        t += dt
    assert p.strikes >= 1
    assert any(v > 0.3 for tt, v in vs if 2.0 < tt < 3.5)
    assert all(abs(v - 0.20) < 1e-9 for tt, v in vs if tt < 2.0)


def test_strike_off_by_default():
    from lite3_obstacle_crossing.climb_profile import ClimbProfile
    p = ClimbProfile(0.20, 2.0, 0.0, 0.0, env={})
    for i in range(80):
        p.speed(i * 0.05, 0.1, 0.0, 0.0)
    assert p.strikes == 0


def test_strike_on_pitch_rate():
    from lite3_obstacle_crossing.climb_profile import ClimbProfile
    import math
    p = ClimbProfile(0.20, 2.0, 0.0, 0.0, env={'LITE3_CLIMB_TRIGGER_DEG': '90'}, strike=True)
    t, a = 0.0, 0.0
    while t < 1.5:
        p.speed(t, a, 0.0, 0.0); a += 0.01; t += 0.05
    # 20 deg nose up (pitch negative) in 0.25 s
    for i in range(6):
        p.speed(t, a, 0.0, -math.radians(4 * i)); a += 0.01; t += 0.05
    assert p.strikes == 1


def test_strike_stops_against_a_flat_wall():
    from lite3_obstacle_crossing.climb_profile import ClimbProfile
    p = ClimbProfile(0.20, 2.0, 0.0, 0.0, env={}, strike=True)
    t, a = 0.0, 0.0
    while t < 30.0:
        v = p.speed(t, a, 0.0, 0.0)
        a += (v if t < 1.5 else 0.0) * 0.05
        t += 0.05
    assert p.strikes == 2
