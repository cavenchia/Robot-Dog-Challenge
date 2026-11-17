"""Lite3 /simple_cmd codes (see notes/lite3-capabilities.md section 4).

The gait codes are community-documented and UNTESTED on the course robots.
Test each one once in open space, with a hand on the remote, before relying on it.
"""

AUTO_MODE = 0x21010C03      # obey /cmd_vel (the lab's lite3_auto)
MANUAL_MODE = 0x21010C02    # remote drives (lite3_manual)
STAND_SIT = 0x21010202      # toggle
SOFT_ESTOP = 0x21020C0E

# AI state (official Motion Host interface V1.1.0). Only these three are defined on purpose:
# the AI sub-modes Jump (0x21010529), Stand (0x2101052C) and Fast (0x2101052E) are NOT to be
# used (stunts are banned and can damage the robot). Gait codes below are invalid in AI state.
AI_ENTER = 0x21010528
AI_EXIT = 0x2101052B
AI_BASIC = 0x2101052A

GAITS = {
    'flat_slow': 0x21010300,
    'flat_medium': 0x21010307,
    'flat_fast': 0x21010303,
    'flat_crawl': 0x21010406,
    'rug_general': 0x21010401,   # steps <= 12 cm, slopes <= 30 deg
    'rug_grip': 0x21010402,      # slopes <= 40 deg, slippery
    'rug_h_step': 0x21010407,    # steps <= 15 cm
}


def simple_cmd(msg_cls, code):
    m = msg_cls()
    m.cmd_code = int(code)
    m.size = 0
    m.type = 0
    return m


# Our own nodes that listen to /simple_cmd (to follow gait changes). They don't count as the
# robot driver when waiting for a subscriber.
OUR_NODES = {'crossing_manager', 'mission_runner', 'teleop_override', 'override_script'}


def driver_subscribers(publisher, node=None):
    if node is None:
        return publisher.get_subscription_count()
    infos = node.get_subscriptions_info_by_topic(publisher.topic_name)
    return sum(1 for i in infos if i.node_name not in OUR_NODES)


def wait_for_subscriber(publisher, timeout=5.0, logger=None, node=None):
    """A one-shot /simple_cmd from a fresh node is lost if discovery hasn't matched the
    driver's subscription yet. Wait for it (max `timeout` s). Returns True if matched.
    Pass `node` to ignore our own nodes' subscriptions."""
    import time
    end = time.monotonic() + timeout
    while driver_subscribers(publisher, node) == 0 and time.monotonic() < end:
        time.sleep(0.05)
    ok = driver_subscribers(publisher, node) > 0
    if not ok and logger is not None:
        logger.warn(f'nobody subscribes to {publisher.topic_name}: is the robot driver running?')
    return ok
