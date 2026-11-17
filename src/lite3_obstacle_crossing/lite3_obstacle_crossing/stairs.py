"""STAIRS: the stairs crossing, one function a teammate owns (caven 2026-11-13, Iyaad).

The mission finds the stairs and lines the dog up in front of them; crossing_manager then calls
STAIRS(run) to get it over them, and takes over again afterwards. See docs/STAIRS_FUNCTION.md
for the contract and how to test it.

Edit STAIRS below. Its default, default_stairs(run), is the crossing every training round has
used so far: the plan from config/obstacles.yaml (H-Step gait, the stairs' segments) driven
straight on odometry, with the stall and tilt checks of crossing_manager.drive_straight.
"""
import math
import time


class StairsRun:
    """What STAIRS gets: the crossing_manager node, the action goal and the stairs track, plus
    the plain moves it needs. Every move checks for cancel and the manual override (and raises
    if either happens: let it propagate)."""

    def __init__(self, cm, gh, obstacle, plan):
        self.cm = cm                  # the CrossingManager node (everything else is on it)
        self.gh = gh                  # the action goal handle (cancel checks, feedback)
        self.obstacle = obstacle      # lite3_obstacle_msgs/Obstacle: the stairs track
        self.plan = plan              # [Segment(gait, distance, speed)] from obstacles.yaml
        self.log = cm.get_logger()

    # --- what the dog sees -------------------------------------------------------------
    def pose(self):
        """(x, y, yaw) of the body in the map frame, or None."""
        return self.cm.robot(self.cm.p['global_frame'])

    def odom_pose(self):
        """(x, y, yaw) in the odom frame (smooth, no SLAM jumps), or None."""
        return self.cm.robot(self.cm.p['odom_frame'])

    def tilt(self):
        """(roll, pitch) in radians from the IMU, or None before the first message."""
        return getattr(self.cm, 'tilt', None)

    def first_step_height(self):
        return float(self.obstacle.entry_step_height)

    def depth(self):
        """Stairs depth seen from the front (m). The far side is often hidden: a lower bound."""
        return float(self.obstacle.depth)

    # --- moves -------------------------------------------------------------------------
    def gait(self, name, gap=None):
        """Switch gait by name from config/obstacles.yaml (e.g. 'rug_h_step', 'flat_slow').
        Stands still before and after, as the real dog needs. With `gap` (s) and a manager that
        has quick_switch_gait, only a short zero-velocity gap is used (the dog takes the new gait
        when the command drops to zero for a moment and starts again)."""
        if name != self.cm.current_gait:
            if gap is not None and hasattr(self.cm, 'quick_switch_gait'):
                self.cm.quick_switch_gait(name, self.gh, gap)
            else:
                self.cm.switch_gait(name, self.gh)

    def walk(self, distance, speed, timeout=None, check_tilt=True, state='CROSS'):
        """Walk `distance` m straight ahead at `speed` m/s on odometry. Raises Retry on a
        stall or timeout (run.walked() says how far it got) and Abort on too much tilt."""
        if timeout is None:
            timeout = distance / max(speed, 0.02) * self.cm.p['cross_timeout_factor'] \
                + self.cm.p['cross_timeout_extra']
        self.cm.drive_straight(distance, speed, self.gh, state, timeout, check_tilt)

    def walked(self):
        """How far the last walk() got (m)."""
        return float(getattr(self.cm, 'last_along', 0.0))

    def velocity(self, vx=0.0, vy=0.0, wz=0.0):
        """One velocity command (m/s, m/s, rad/s). Send it at ~cmd_rate yourself; stop()."""
        self.cm.check_cancel(self.gh)
        self.cm.send_vel(vx, vy, wz)

    def stop(self, seconds=0.0):
        """Stand still (zero velocity) for `seconds`."""
        self.cm.hold(seconds, self.gh) if seconds > 0 else self.cm.send_vel()

    def state(self, name, progress=0.0):
        """Shown on /crossing_manager/state and the action feedback (e.g. 'CROSS:STEP2')."""
        self.cm.set_state(name, self.gh, progress)

    # --- outcomes ----------------------------------------------------------------------
    def retry(self, why, went_in=0.0):
        """Give up this try: the manager backs out went_in m and tries again (up to its retry
        count), then hands back to the mission."""
        from .crossing_manager import Retryable
        raise Retryable(why, went_in)

    def abort(self, why):
        """Give up on these stairs for good (the dog is stuck on them, or it's unsafe)."""
        from .crossing_manager import Aborted
        raise Aborted(why)


def default_stairs(run):
    """The crossing every training round has used: the obstacles.yaml plan, segment by
    segment, with crossing_manager's stall, tilt and short-of-the-end rules."""
    run.cm.run_plan(run.obstacle, run.plan, run.gh)


# ===================== Iyaad's STAIRS: knobs to tune on the dog =====================
USE_AI = True               # True: STAIRS = enter the AI gait, walk over, leave it (no gait switching)
AI_SPEED = 0.15             # m/s forward command in AI Basic (teleop in AI is FAST: keep this low)
AI_EXIT_M = 0.5             # extra metres after level at the bottom before leaving AI
AI_ENTER_WAIT_S = 2.0       # after Enter AI, before Basic
AI_BASIC_WAIT_S = 1.5       # after Basic, before moving
AI_LEAVE_WAIT_S = 2.0       # after Exit AI, before the flat gait / auto mode
USE_MINE = True
GAIT_UP = 'rug_h_step'      # gait for the climb
GAIT_DOWN = 'rug_h_step'    # gait for the top tread and the way down (switched with a short gap)
SWITCH_GAP_S = 0.25         # zero-velocity gap used for that switch          # False = go back to the old one-pass default
UP_SPEED = 0.08          # m/s climbing
TOP_SPEED = 0.05         # m/s creeping across the top tread
DOWN_SPEED = 0.05        # m/s going down (slower than up)
TOP_PAUSE = 0.0          # s standing still on top before going down
CLIMB_DEG = 6.0          # |pitch| above this = "on the slope"
LEVEL_DEG = 3.0          # |pitch| below this = "level again"
ROLL_LIMIT_DEG = 12.0    # sideways lean: stop and let it settle (pitch is NOT limited)
ROLL_SETTLE_S = 3.0      # how long to wait for the roll to settle before moving on
PITCH_UP_SIGN = 1        # +1 if nose-up pitch reads positive on this dog; flip to -1 if not
MAX_UP_M = 1.2           # safety caps on each phase (metres along the stairs)
MAX_TOP_M = 0.5
MAX_DOWN_M = 1.2
EXIT_M = 0.45            # extra walk after level at the bottom so the back legs are off
RATE = 20.0              # Hz for the control loop


def _deg(rad):
    return math.degrees(rad)


def _along(run, start):
    """Metres walked from `start` (odom x, y)."""
    p = run.odom_pose()
    return 0.0 if p is None or start is None else math.hypot(p[0] - start[0], p[1] - start[1])


def _phase(run, name, speed, max_m, done, start, trk, coast=False):
    """Walk forward at `speed` until done(pitch_deg, roll_deg) is true. Gives up past max_m."""
    run.state(name)
    t0 = time.time()
    while True:
        roll, pitch = run.tilt() or (0.0, 0.0)
        pitch_deg = PITCH_UP_SIGN * _deg(pitch)
        roll_deg = _deg(roll)
        went_t = trk['est']                      # metres we have commanded so far (upper bound)
        went_o = _along(run, start)              # odometry; ignore it if it jumps (bad odom)
        if start is None or run.odom_pose() is None:
            went = went_t                        # no odometry: count commanded distance
        else:
            went = went_o if abs(went_o - went_t) < 0.5 + 0.5 * went_t else went_t
        run.log.info(f'{name}: pitch {pitch_deg:+.1f} roll {roll_deg:+.1f} went {went:.2f} m')
        if abs(roll_deg) > ROLL_LIMIT_DEG:
            # leaning sideways: freeze and let the dog steady itself, never abort
            run.stop()
            run.log.warn(f'{name}: roll {roll_deg:+.1f} deg, holding still to settle')
            t_hold = time.time()
            while time.time() - t_hold < ROLL_SETTLE_S:
                r, _ = run.tilt() or (0.0, 0.0)
                if abs(_deg(r)) < ROLL_LIMIT_DEG * 0.6:
                    break
                run.stop()
                time.sleep(1.0 / RATE)
            else:
                if went < 0.3:   # still on the flat floor: back out and line up again
                    run.retry(f'{name}: rolling {roll_deg:.0f} deg at the start', went)
            continue
        if done(pitch_deg, roll_deg):
            if not coast:
                run.stop()
            return went
        if went > max_m or time.time() - t0 > max_m / max(speed, 0.02) * 3 + 10:
            # never saw the pitch change: don't abort, just move on to the next phase
            if not coast:
                run.stop()
            run.log.warn(f'{name}: no pitch change after {went:.2f} m, moving on')
            return went
        run.velocity(speed, 0.0, 0.0)
        trk['est'] += speed / RATE
        time.sleep(1.0 / RATE)


def iyaad_stairs(run):
    run.gait(GAIT_UP)
    p = run.odom_pose()
    start = (p[0], p[1]) if p else None
    trk = {'est': 0.0}

    # 1. UP: walk until the nose is clearly up (on the steps)...
    _phase(run, 'STAIRS:UP_START', UP_SPEED, 0.8, lambda pd, rd: pd > CLIMB_DEG, start, trk)
    # ...then keep climbing until the body is level again = on the top tread
    _phase(run, 'STAIRS:UP', UP_SPEED, MAX_UP_M, lambda pd, rd: abs(pd) < LEVEL_DEG, start, trk)

    # 2. TOP: switch gait with a short gap (no pause) if asked, then creep until the nose tips down (front legs over the edge)
    run.state('STAIRS:TOP_PAUSE')
    if GAIT_DOWN != GAIT_UP:
        run.stop(SWITCH_GAP_S / 2)
        run.gait(GAIT_DOWN, gap=SWITCH_GAP_S)
    if TOP_PAUSE > 0:
        run.stop(TOP_PAUSE)
    _phase(run, 'STAIRS:TOP', TOP_SPEED, MAX_UP_M + MAX_TOP_M,
           lambda pd, rd: pd < -CLIMB_DEG, start, trk)

    # 3. DOWN: slow until level at the bottom, then walk on so the back legs clear
    _phase(run, 'STAIRS:DOWN', DOWN_SPEED, MAX_UP_M + MAX_TOP_M + MAX_DOWN_M,
           lambda pd, rd: abs(pd) < LEVEL_DEG, start, trk)
    run.state('STAIRS:EXIT')
    # timed walk (no odometry, no 35 deg pitch cut-off)
    t_end = time.time() + EXIT_M / DOWN_SPEED
    while time.time() < t_end:
        run.velocity(DOWN_SPEED, 0.0, 0.0)
        time.sleep(1.0 / RATE)
    run.stop()


def _send(run, code, label):
    run.log.info(f'{label} ({hex(code)})')
    run.cm.send_code(code, label)


def ai_stairs(run):
    """STAIRS in the AI gait: Enter AI, pick Basic, send a slow forward command until the dog has
    gone up, over and down (read from the IMU pitch), then Exit AI and go back to flat_slow + auto.
    No gait switching while on the stairs. The AI gait does the footwork; we only steer straight,
    watch roll and always leave AI, even on an error or Ctrl-C."""
    from . import lite3_commands as cmds
    run.state('STAIRS:AI_ENTER')
    run.stop(0.5)
    try:
        _send(run, cmds.AI_ENTER, 'enter AI')
        run.stop(AI_ENTER_WAIT_S)
        _send(run, cmds.AI_BASIC, 'AI Basic')
        run.stop(AI_BASIC_WAIT_S)
        p = run.odom_pose()
        start = (p[0], p[1]) if p else None
        trk = {'est': 0.0}
        _phase(run, 'STAIRS:AI_UP_START', AI_SPEED, 0.8, lambda pd, rd: pd > CLIMB_DEG, start, trk, True)
        _phase(run, 'STAIRS:AI_UP', AI_SPEED, MAX_UP_M, lambda pd, rd: abs(pd) < LEVEL_DEG, start, trk, True)
        _phase(run, 'STAIRS:AI_TOP', AI_SPEED, MAX_UP_M + MAX_TOP_M, lambda pd, rd: pd < -CLIMB_DEG,
               start, trk, True)
        _phase(run, 'STAIRS:AI_DOWN', AI_SPEED, MAX_UP_M + MAX_TOP_M + MAX_DOWN_M,
               lambda pd, rd: abs(pd) < LEVEL_DEG, start, trk, True)
        run.state('STAIRS:AI_EXIT_WALK')
        t_end = time.time() + AI_EXIT_M / max(AI_SPEED, 0.02)
        while time.time() < t_end:
            run.velocity(AI_SPEED, 0.0, 0.0)
            time.sleep(1.0 / RATE)
    finally:
        for _ in range(5):                  # stop first, whatever happened
            try:
                run.velocity(0.0, 0.0, 0.0)
            except Exception:
                break
            time.sleep(0.05)
        run.state('STAIRS:AI_LEAVE')
        try:
            _send(run, cmds.AI_EXIT, 'exit AI')
            run.stop(AI_LEAVE_WAIT_S)
            run.cm.current_gait = None      # unknown after AI: the next gait switch must really be sent
            _send(run, cmds.AUTO_MODE, 'auto mode')
            run.stop(0.5)
        except Exception as e:
            run.log.error(f'could not leave AI cleanly: {e}. Use the remote / lite3_manual')


def STAIRS(run):
    """Cross the stairs. Called squared up in front of them; return once over, or
    run.retry(...) / run.abort(...)."""
    if USE_AI:
        return ai_stairs(run)
    if not USE_MINE:
        return default_stairs(run)
    iyaad_stairs(run)


__all__ = ['STAIRS', 'StairsRun', 'default_stairs']
