"""Manual override plumbing: the controller (teleop side) and the listener (mission side)."""

import time

import pytest

rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import Twist  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy  # noqa: E402

from lite3_obstacle_crossing.override import OverrideController, OverrideListener  # noqa: E402
from lite3_obstacle_crossing.teleop_override import key_to_velocity  # noqa: E402


def test_key_mapping():
    assert key_to_velocity('w', 0.2, 0.4) == (0.2, 0.0, 0.0)
    assert key_to_velocity('s', 0.2, 0.4) == (-0.2, 0.0, 0.0)
    assert key_to_velocity('q', 0.2, 0.4) == (0.0, 0.0, 0.4)
    assert key_to_velocity('e', 0.2, 0.4) == (0.0, 0.0, -0.4)
    assert key_to_velocity('a', 0.2, 0.4)[1] > 0
    assert key_to_velocity('r', 0.2, 0.4) is None


@pytest.fixture
def ros():
    rclpy.init()
    ex = MultiThreadedExecutor(num_threads=2)
    nodes = []

    def make(name):
        n = rclpy.create_node(name)
        nodes.append(n)
        ex.add_node(n)
        return n

    yield make, ex
    for n in nodes:
        n.destroy_node()
    rclpy.shutdown()


def spin_for(ex, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        ex.spin_once(timeout_sec=0.02)


def test_engage_drive_release(ros):
    make, ex = ros
    listener = OverrideListener(make('mission_side'))
    teleop = make('teleop_side')
    ctl = OverrideController(teleop, hold=0.3)
    vels = []
    teleop.create_subscription(Twist, '/cmd_vel', lambda m: vels.append(m.linear.x),
                               QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
    spin_for(ex, 0.5)
    assert not listener.engaged

    ctl.set_velocity(0.1, 0.0, 0.0)          # a drive key takes over by itself
    spin_for(ex, 0.25)
    assert listener.engaged and listener.engaged_count == 1
    assert 0.1 in vels                        # driving while the key is held
    spin_for(ex, 0.5)
    vels.clear()
    spin_for(ex, 0.3)
    assert vels and all(v == 0.0 for v in vels)   # key let go: zero, not silence

    t = time.monotonic()
    ex.spin_once(timeout_sec=0.01)
    import threading
    th = threading.Thread(target=ctl.release, args=('skip',))
    th.start()
    while th.is_alive():
        ex.spin_once(timeout_sec=0.02)
    spin_for(ex, 0.3)
    assert not listener.engaged
    assert listener.command_since(t) == 'skip'
    vels.clear()
    spin_for(ex, 0.3)
    assert not vels                           # released: the teleop is silent

    t = time.monotonic()                      # the teleop's g key: start a waiting mission
    ctl.send_command('start')
    spin_for(ex, 0.3)
    assert listener.command_since(t) == 'start'
    assert not listener.engaged


def test_late_joiner_sees_override(ros):
    """The override is latched: a node started after the takeover still sees it."""
    make, ex = ros
    ctl = OverrideController(make('teleop_side'))
    ctl.engage()
    spin_for(ex, 0.2)
    listener = OverrideListener(make('late_mission'))
    spin_for(ex, 0.5)
    assert listener.engaged
