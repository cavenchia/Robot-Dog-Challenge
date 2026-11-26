"""STAIRS: the stairs crossing, one function a teammate owns (caven 2026-11-13, Iyaad).

The mission finds the stairs and lines the dog up in front of them; crossing_manager then calls
STAIRS(run) to get it over them, and takes over again afterwards. See docs/STAIRS_FUNCTION.md
for the contract and how to test it.

Edit STAIRS below. Its default, default_stairs(run), is the crossing every training round has
used so far: the plan from config/obstacles.yaml (H-Step gait, the stairs' segments) driven
straight on odometry, with the stall and tilt checks of crossing_manager.drive_straight.

AI gait (course staff, 2026-11-17; on by default on the real dog, caven 2026-11-20; the sims keep
stairs_ai false because they can't simulate it): with stairs_ai true, STAIRS
enters the AI gait at the line-up spot (0.45 m before the first step, inside the cell before),
walks over slowly, and exits AI once level past the stairs (inside the cell after). It is used
only on a track that passes ai_label_check(); anything else goes the old way. Exit AI runs on
every way out (done, retry, abort, cancel, override, timeout, Ctrl-C). Based on Iyaad's AI
STAIRS (branch iyaad/stairs, 2026-11-18).
"""
import math
import os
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
    def gait(self, name):
        """Switch gait by name from config/obstacles.yaml (e.g. 'rug_h_step', 'flat_slow').
        Stands still before and after, as the real dog needs."""
        if name != self.cm.current_gait:
            self.cm.switch_gait(name, self.gh)

    def walk(self, distance, speed, timeout=None, check_tilt=True, state='CROSS'):
        """Walk `distance` m straight ahead at `speed` m/s on odometry. Raises Retry on a
        stall or timeout (run.walked() says how far it got) and Abort on too much tilt."""
        if timeout is None:
            timeout = distance / max(speed, 0.02) * self.cm.p['cross_timeout_factor'] \
                + self.cm.p['cross_timeout_extra']
        self.cm.drive_straight(distance, speed, self.gh, state, timeout, check_tilt)

    def enter_ai(self):
        """Stand still and enter the AI gait. Only from ai_stairs(), which always exits."""
        self.cm.enter_ai(self.gh)

    def exit_ai(self, reason=''):
        """Stop and leave the AI gait (back to auto mode; gait unknown). Never raises."""
        return self.cm.exit_ai(reason)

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


# ===================== AI gait STAIRS (Iyaad's, knobs to tune on the dog) =====================
AI_MAX_SPEED = 1.00         # m/s hard cap (caven 26 Nov 15:12Z: "faster than 0.2 ... 1m/s is fine too")
AI_EXIT_M = float(os.environ.get('LITE3_AI_EXIT_M', '0.45'))  # walk on this far once level past the stairs, then leave AI
AI_FIND_CLIMB_M = 1.2       # no nose-up pitch within this far (REAL odometry): not stairs, leave AI
# caven 26 Nov 15:02Z: once squared up, commit; the AI gait gets the dog across. Real dog
# stairs_one: "no pitch change after 1.08 m" was commanded distance, the dog stood at the
# first step (HANDOVER stuck at (0.20,0.03)). The find-climb check counts odometry only
# TA rule: AI on at most 1 cell before the stairs and off at most 1 cell after.
CELL_M = 1.02
AI_MAX_ENTER_M = 0.9        # enter AI only this close to the first step (inside the cell before)
# Never walk further than this in AI from where it was entered (m): from the first step, the
# stairs cell and the cell after are 2 x 1.02 m; AI is off 0.1 m before that ends, and in any
# case after 2.3 m. The crossing manager's AI guard enforces the same limit on its own.
AI_AFTER_ENTRY_M = 2 * CELL_M - 0.1
AI_MAX_TOTAL_M = 2.3
AI_MAX_S = 60.0             # and never longer than this in AI
CLIMB_DEG = 6.0             # |pitch| above this = on the slope
LEVEL_DEG = 3.0             # |pitch| below this = level again
ROLL_LIMIT_DEG = 12.0       # sideways lean: stop and let it settle
ROLL_SETTLE_S = 3.0
PITCH_UP_SIGN = 1           # +1: nose-up pitch reads positive (checked on the dog)
MAX_UP_M = 1.2              # cumulative caps per phase (metres along the stairs)
MAX_TOP_M = 0.5
MAX_DOWN_M = 1.2
RATE = 20.0                 # Hz control loop
LEVEL_START_DEG = 5.0       # must stand this level before entering AI (not already on something)


class _AiTimeout(Exception):
    pass


def ai_label_check(run):
    """(ok, why): enter AI only on a track that really is the stairs. Points scored in AI on any
    other cell don't count, so a wrong label must never put the dog in AI."""
    cm, o = run.cm, run.obstacle
    if getattr(o, 'id', None) in getattr(cm, '__dict__', {}).get('stairs_retyped', ()):
        # STAIRS_CHECK yes / DEPTH_STAIRS stairs-like squared up: committed, label checks
        # skipped (caven 26 Nov 15:02Z); the level and 1-cell checks still apply
        return _ai_pose_check(run)
    shaped = getattr(o, 'type', 'stairs') != 'stairs' and \
        getattr(cm, 'stairs_shaped_step', lambda _o: False)(o)
    if shaped:
        # measured stairs-shaped (0.50-0.88 m tall, a 0.6-1.0 m face, first step up to 22 cm;
        # no tile stands that tall): the AI stairs whatever its label (caven 2026-11-25 card
        # "Yes, AI when stairs-shaped"). The level and 1-cell checks below still apply
        return _ai_pose_check(run)
    if getattr(o, 'type', 'stairs') != 'stairs':
        return False, f'track type is {o.type}'
    if getattr(cm, 'planned_type', 'stairs') != 'stairs':
        return False, f'crossing was planned as {cm.planned_type}'
    if not getattr(o, 'confirmed', True):
        return False, 'track not confirmed'
    t = None
    cfg = getattr(cm, 'config', None)
    if cfg is not None and hasattr(cfg, 'type_by_name'):
        t = cfg.type_by_name('stairs')
    lo, hi = getattr(t, 'entry_step_height', (0.13, 0.18)) if t is not None else (0.13, 0.18)
    h = float(o.entry_step_height)
    # a track already typed stairs: its first step may drift a little after typing (sims read
    # the real stairs 0.14-0.19); up to the stairs-shaped cap (22 cm), not the typing range
    # (0.08-0.28: the LiDAR over-reads the first step 5-8 cm, the real stairs read 0.233 on the
    # real dog stairs_one and depth 0.13-0.14; caven 26 Nov 15:02Z, commit once square)
    lo, hi = min(lo, 0.08), max(hi, 0.28)
    if not lo <= h <= hi:
        return False, f'first step {h:.3f} m outside the stairs range {lo:.2f}-{hi:.2f} m'
    inner = getattr(t, 'inner_height', None) if t is not None else None
    if inner is not None and hasattr(o, 'max_height') and float(o.max_height) < inner[0]:
        return False, f'highest point {float(o.max_height):.2f} m: lower than the stairs top'
    live = cm.track_by_id(o.id) if hasattr(cm, 'track_by_id') and hasattr(o, 'id') else None
    if live is not None and live.type != 'stairs':
        return False, f'live track {o.id} now reads {live.type}'
    return _ai_pose_check(run)


def _ai_pose_check(run):
    """(ok, why): standing level, within the 1-cell rule of the first step."""
    tilt = run.tilt()
    if tilt is not None and max(abs(math.degrees(a)) for a in tilt) > LEVEL_START_DEG:
        return False, 'not standing level before the stairs'
    d = entry_distance(run)
    if d is None:
        return False, 'no pose or stairs entry: cannot check the 1-cell rule'
    if d > AI_MAX_ENTER_M:
        return False, f'{d:.2f} m from the first step: more than {AI_MAX_ENTER_M} m (1-cell rule)'
    return True, 'stairs'


def entry_distance(run):
    """Metres from the body to the stairs' first step edge, along the crossing direction
    (map frame), or None. 0.45 m (cross_standoff) when STAIRS is called normally."""
    e = getattr(run.obstacle, 'entry_pose', None)
    r = run.pose()
    if e is None or r is None:
        return None
    q = e.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    dx, dy = e.position.x - r[0], e.position.y - r[1]
    return dx * math.cos(yaw) + dy * math.sin(yaw)


def ai_max_m(run):
    """How far the dog may walk in AI from here: out of AI inside the cell after the stairs."""
    d = entry_distance(run)
    return min(AI_MAX_TOTAL_M, (d if d is not None else 0.45) + AI_AFTER_ENTRY_M)


def _ai_speed(run):
    v = float(run.cm.p.get('stairs_ai_speed', 0.12))
    return max(0.03, min(v, AI_MAX_SPEED))


def _along(run, start):
    """Metres walked from `start` (odom x, y)."""
    p = run.odom_pose()
    return 0.0 if p is None or start is None else math.hypot(p[0] - start[0], p[1] - start[1])


def _went(run, start, trk):
    """Distance walked in AI: odometry, or the commanded distance when odometry is missing or
    jumps (FAST-LIO on the stairs)."""
    went_t = trk['est']
    if start is None or run.odom_pose() is None:
        return went_t
    went_o = _along(run, start)
    # odometry unless it jumped AHEAD of the command (FAST-LIO on the stairs); behind it is the
    # dog not moving (real dog stairs_one: stood at the first step while the command ran on)
    return went_o if went_o <= went_t + 0.5 else went_t


def _check_ai(run, trk):
    """Raise _AiTimeout past the AI caps, or when the manager's guard (or anyone) left AI."""
    went = _went(run, trk['start'], trk)
    if went > trk['max_m'] or time.monotonic() - trk['t0'] > AI_MAX_S:
        raise _AiTimeout(f'{went:.2f} m / {time.monotonic() - trk["t0"]:.0f} s in AI')
    if not getattr(run.cm, 'in_ai', True) or getattr(run.cm, 'ai_leaving', False):
        raise _AiTimeout('AI was switched off (guard or operator)')
    return went


# Squareness on the stairs (caven 2026-11-21): hold the heading the dog had when it entered AI
# (squared up to the flight) within HOLD_DEG; past that, a small turn-rate correction while
# walking, capped at HOLD_WZ. Never a turn on the spot.
HOLD_DEG = 5.0
HOLD_DEADBAND_DEG = 2.0
HOLD_K = 1.0                # rad/s per rad of heading error
HOLD_WZ = 0.15              # rad/s cap


def _heading_hold(run, trk):
    """Turn rate that keeps the dog square to the stairs: 0 within the dead band, a gentle
    correction beyond it. Logs once when the error passes HOLD_DEG."""
    y0 = trk.get('yaw0')
    p = run.odom_pose()
    if y0 is None or p is None:
        return 0.0
    err = math.atan2(math.sin(p[2] - y0), math.cos(p[2] - y0))
    if abs(math.degrees(err)) <= HOLD_DEADBAND_DEG:
        return 0.0
    if abs(math.degrees(err)) > HOLD_DEG and not trk.get('hold_logged'):
        trk['hold_logged'] = True
        run.log.warn(f'stairs: {math.degrees(err):+.1f} deg off square, correcting')
    return max(-HOLD_WZ, min(HOLD_WZ, -HOLD_K * err))


def _odom_went(run, start, trk):
    """Distance walked by odometry alone (no commanded-distance fallback); the commanded one
    when there is no odometry at all."""
    if start is None or run.odom_pose() is None:
        return trk['est']
    return _along(run, start)


def _odom_zp(run):
    """(z, nose pitch deg) of the body in the odom frame (FAST-LIO), or None."""
    cm = run.cm
    buf = getattr(cm, 'tf_buffer', None)
    if buf is None:
        return None
    try:
        from .ros_utils import lookup_z_tilt, lookup_nose_pitch
        zt = lookup_z_tilt(buf, cm.p['odom_frame'], cm.p['robot_frame'])
        np_ = lookup_nose_pitch(buf, cm.p['odom_frame'], cm.p['robot_frame'])
    except Exception:
        return None
    if zt is None:
        return None
    return zt[0], math.degrees(np_ or 0.0)


def _phase(run, name, speed, max_m, done, start, trk, real=False):
    """Walk forward at `speed` until done(pitch_deg, dz) is true: |pitch| from the IMU (its sign
    is not trusted: real dog 26 Nov stairs_1542 read the climb the other way) and dz the odom
    height over the AI start (None without odometry). Returns True when it was, False past max_m
    (cumulative from the AI start). Raises _AiTimeout past the AI distance/time caps."""
    run.state(name)
    zp = _odom_zp(run)
    imu = run.tilt() or (0.0, 0.0)
    if zp is not None and trk.get('z0') is None:
        trk['z0'] = zp[0]
    run.log.info(f'{name}: IMU pitch {math.degrees(imu[1]):+.1f} roll {math.degrees(imu[0]):+.1f}'
                 + ('' if zp is None else f', odom pitch {zp[1]:+.1f}, z '
                    f'{zp[0] - trk["z0"]:+.3f} m over the AI start'))
    while True:
        roll, pitch = run.tilt() or (0.0, 0.0)
        pitch_deg = PITCH_UP_SIGN * math.degrees(pitch)
        roll_deg = math.degrees(roll)
        zp = _odom_zp(run)
        dz = None if zp is None or trk.get('z0') is None else zp[0] - trk['z0']
        if dz is not None:
            trk['zmax'] = max(trk.get('zmax', 0.0), dz)
            run.cm.ai_top = trk['zmax']
            trk['op_max'] = max(trk.get('op_max', 0.0), abs(zp[1]))
        went = _check_ai(run, trk)
        if abs(roll_deg) > ROLL_LIMIT_DEG:
            # leaning sideways: freeze and let the dog steady itself
            run.stop()
            run.log.warn(f'{name}: roll {roll_deg:+.1f} deg, holding still to settle')
            t_hold = time.monotonic()
            while time.monotonic() - t_hold < ROLL_SETTLE_S:
                r, _ = run.tilt() or (0.0, 0.0)
                if abs(math.degrees(r)) < ROLL_LIMIT_DEG * 0.6:
                    break
                run.velocity(0.0, 0.0, 0.0)       # checks cancel / override
                time.sleep(1.0 / RATE)
            else:
                if went < 0.3:   # still on the floor in front: back out and line up again
                    run.retry(f'{name}: rolling {roll_deg:.0f} deg at the start', went)
            continue
        if done(pitch_deg, dz):
            return True
        w_ = _odom_went(run, start, trk) if real else went
        if w_ > max_m and real and (trk.get('zmax', 0.0) > 0.08 or trk.get('op_max', 0.0) > 8.0):
            # risen or pitched already: on the stairs, never "no climb" (real dog stairs_1542 left
            # AI on top at z +0.23, odom pitch 16.5): on in AI to the distance caps
            run.log.warn(f'{name}: {w_:.2f} m, risen {trk.get("zmax", 0.0):+.2f} m / pitched '
                         f'{trk.get("op_max", 0.0):.0f} deg: on the stairs, going on in AI')
            return True
        if w_ > max_m:
            run.log.warn(f'{name}: no pitch change after {w_:.2f} m'
                         + (' (odometry)' if real else ''))
            return False
        if real and time.monotonic() - trk.get('t_kick', trk['t0']) > 3.0 and \
                _odom_went(run, start, trk) < 0.03 + trk.get('kick_at', 0.0) and \
                speed < AI_MAX_SPEED - 1e-3:
            # not moving in AI at this speed (+0.10 every 3 s; real dog stairs_one: vx 0.12 for 12 s, odom
            # 0.04 m): a little faster, up to the AI cap
            speed = min(AI_MAX_SPEED, speed + 0.10)
            trk['t_kick'], trk['kick_at'] = time.monotonic(), _odom_went(run, start, trk)
            run.log.warn(f'{name}: no progress in AI for 3 s: {speed:.2f} m/s')
        run.velocity(speed, 0.0, _heading_hold(run, trk))
        trk['est'] += speed / RATE
        time.sleep(1.0 / RATE)


def ai_stairs(run):
    """STAIRS in the AI gait: Enter AI (only Enter/Exit, per course staff), send a slow forward
    command until the dog has gone up, over and down (from the IMU pitch), walk AI_EXIT_M on,
    then Exit AI. The AI gait does the footwork; we only send forward speed and watch roll.
    Exit AI always runs (finally), and the manager's finally and shutdown run it again if needed."""
    speed = _ai_speed(run)
    max_m = ai_max_m(run)
    run.log.info(f'STAIRS in AI gait at {speed:.2f} m/s, at most {max_m:.2f} m in AI')
    p = run.odom_pose()
    start = (p[0], p[1]) if p else None
    run.cm.ai_top = None
    trk = {'est': 0.0, 't0': time.monotonic(), 'start': start, 'max_m': max_m,
           'yaw0': p[2] if p else None}
    if hasattr(run.cm, 'set_ai_guard'):
        run.cm.set_ai_guard(max_m, AI_MAX_S)
    try:
        run.enter_ai()
        trk['t0'] = time.monotonic()
        # by |pitch| or the odom height (z up 0.10 = climbing, a +0.20 m plateau = the top, back
        # within 0.05 m after 1.8 m = down): the IMU pitch sign read the climb backwards on the
        # real dog (stairs_1537/1539/1542 phases ended on distance at +-25 deg odom pitch)
        if not _phase(run, 'STAIRS:AI_UP_START', speed, AI_FIND_CLIMB_M,
                      lambda pd, dz: abs(pd) > CLIMB_DEG or (dz is not None and dz > 0.10),
                      start, trk, real=True):
            went = _went(run, start, trk)
            run.stop()
            run.exit_ai('no climb: not stairs')
            run.abort(f'AI: walked {went:.2f} m and never pitched up: not the stairs')
        _phase(run, 'STAIRS:AI_UP', speed, MAX_UP_M,
               lambda pd, dz: (abs(pd) < LEVEL_DEG) if dz is None else
               (dz >= 0.20 and abs(pd) < LEVEL_DEG + 2.0) or dz >= 0.30, start, trk)
        _phase(run, 'STAIRS:AI_TOP', speed, MAX_UP_M + MAX_TOP_M,
               lambda pd, dz: (abs(pd) > CLIMB_DEG) if dz is None else
               trk.get('zmax', 0.0) - dz > 0.06, start, trk)
        _phase(run, 'STAIRS:AI_DOWN', speed, MAX_UP_M + MAX_TOP_M + MAX_DOWN_M,
               lambda pd, dz: (abs(pd) < LEVEL_DEG) if dz is None else
               dz < 0.05 and (_odom_went(run, start, trk) >= 1.8 or abs(pd) < LEVEL_DEG),
               start, trk)
        zp_ = _odom_zp(run)
        run.log.info('STAIRS:AI_DOWN done: IMU pitch '
                     f'{math.degrees((run.tilt() or (0.0, 0.0))[1]):+.1f}'
                     + ('' if zp_ is None or trk.get('z0') is None else
                        f', odom pitch {zp_[1]:+.1f}, z {zp_[0] - trk["z0"]:+.3f} m, top '
                        f'{trk.get("zmax", 0.0):+.2f} m'))
        run.state('STAIRS:AI_EXIT_WALK')
        target = _went(run, start, trk) + AI_EXIT_M
        while _went(run, start, trk) < min(target, max_m - 0.05):
            _check_ai(run, trk)
            run.velocity(speed, 0.0, _heading_hold(run, trk))
            trk['est'] += speed / RATE
            time.sleep(1.0 / RATE)
        run.stop()
    except _AiTimeout as e:
        run.log.error(f'AI cap reached ({e}): stopping and leaving AI')
        run.stop()
        run.exit_ai('AI distance/time cap')
        if _went(run, start, trk) < 1.0:
            run.abort(str(e))
        # far enough to be past the stairs: carry on as crossed
    finally:
        if not run.exit_ai('stairs done'):
            run.log.error('could not leave AI cleanly: use the remote / lite3_manual')
    run.state('STAIRS:AI_LEFT')


def STAIRS(run):
    """Cross the stairs. Called squared up in front of them; return once over, or
    run.retry(...) / run.abort(...)."""
    if run.cm.p.get('stairs_ai', False):
        ok, why = ai_label_check(run)
        if ok:
            return ai_stairs(run)
        # no H-Step stairs crossing while AI is on (caven 2026-11-21: the AI gait replaces it,
        # with none of its stall / wait-for-a-person conditions). Too far or not level: line
        # up again; not the stairs by its label: not crossed at all
        # A track not labelled stairs (type, plan or live type) is crossed as what it is.
        if why.startswith(('track type is', 'crossing was planned as', 'live track')):
            return default_stairs(run)
        if 'm from the first step' in why or 'not standing level' in why or \
                'no pose' in why or 'not confirmed' in why:
            run.retry(f'AI stairs: {why}: lining up again')
        run.abort(f'AI stairs: not entering AI ({why}); no H-Step stairs crossing while '
                  'stairs_ai is on')
    return default_stairs(run)


__all__ = ['STAIRS', 'StairsRun', 'default_stairs', 'ai_stairs', 'ai_label_check']
