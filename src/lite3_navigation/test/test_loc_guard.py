import math

from lite3_navigation.loc_guard import tf_jump, yaw_of


def test_smooth_corrections_are_not_jumps():
    assert tf_jump((0.0, 0.0, 0.0), (0.03, -0.02, math.radians(1.0))) is None
    assert tf_jump(None, (5.0, 5.0, 1.0)) is None


def test_a_sudden_shift_or_turn_is_a_jump():
    j = tf_jump((1.0, 1.0, 0.0), (1.3, 1.0, 0.0))
    assert j is not None and abs(j['dist'] - 0.3) < 1e-6
    j = tf_jump((0.0, 0.0, math.radians(179.0)), (0.0, 0.0, math.radians(-165.0)))
    assert j is not None and abs(j['dyaw_deg'] - 16.0) < 0.1      # across +-180
    assert tf_jump((0.0, 0.0, 0.0), (0.15, 0.0, 0.0), jump_dist=0.1) is not None


def test_yaw_of_quaternion():
    a = 0.7
    assert abs(yaw_of((0.0, 0.0, math.sin(a / 2), math.cos(a / 2))) - a) < 1e-9
