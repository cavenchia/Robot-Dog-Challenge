"""Terrain climbing behaviour profile (caven 2026-11-24). OFF by default: LITE3_TERRAIN_PROFILE=climb
turns it on; terrain.TERRAIN then crosses every terrain tile with profile_terrain() below.

Built from custom_code.py on branch claude/terrain_test (the teammates' real-dog terrain
findings, 20-24 Nov) and the IMU speed push in climb_profile.py, cut to fit
docs/CONFIRMED_RULES.md. What it keeps from custom_code, and what the rules changed:

  kept     settle before and after the crossing: stand still until roll and pitch are under
           6 deg and the body has stopped moving (the real dog needed 3-5 s after a step in
           or out), instead of a fixed hold.
  kept     a stall on the way over is tried again: settle, back up 10 cm slowly when that is
           safe, and walk at it again (custom_code: no limit on the tries). Here the tries
           run until LITE3_PROFILE_RETRY_S (90 s) is spent, so the mission's own retries and
           the teleop HANDOVER (C15) still get their turn in a 12-minute run; 0 = no limit.
  kept     per-terrain numbers in one table (PROFILES), easy to change after a real run.
  added    the IMU nose-up push (climb_profile.py, 0.35 m/s while climbing, back to the plan
           speed once level, plan speed for the last 0.25 m to centre), on for every
           profiled crossing.
  changed  gait: the crossing plan's own gait (rugged General for a box step-up under
           LITE3_BOX_TILES, C12), not custom_code's H-Step everywhere.
  changed  speed: never under LITE3_TERRAIN_MIN_SPEED (0.20 m/s, caven 24 Nov), also backing up
           and the last move (custom_code used 0.05-0.08).
  changed  one committed move over the tile (C1: never stop straddling an edge), so no
           paused 20 cm chunks (custom_code's committed=True).
  changed  the 10 cm back-up only while the body has not risen onto the tile (under 8 cm up,
           under 6 deg: the stall is at the box face, the edge is in front of the nose). Raised
           or leaning, it does not back up (C15) and walks at it again from where it stands.
  left out custom_code's mid-cell wall check with 90-180 deg turns on the tile, and the roller
           cell (a 15 cm H-Step limit; the real pipe is 34 cm and goes in General with the
           stall push, C13). The cell planner already picks a straight crossing.

Everything else is the crossing manager's run_plan as before: stall push, below_box, nose
check, short-of-the-end rule, tilt abort. The Gazebo sim is kinematic, so a sim run shows this
logic runs and how long it takes, never whether the real dog gets up a step faster.
"""

import math
import os
import time
from dataclasses import dataclass, replace


def _f(name, default):
    try:
        return float(os.environ.get(name, default))
    except ValueError:
        return float(default)


def mode():
    """'climb' (this profile), 'rithika' (custom_code.py as written, sim A/B only) or ''."""
    m = os.environ.get('LITE3_TERRAIN_PROFILE', '').strip().lower()
    return 'climb' if m in ('climb', 'true', '1') else m


def enabled():
    """'climb', or 'strike' = climb plus the early-strike reflex (climb_profile.py)."""
    return mode() in ('climb', 'strike')


@dataclass
class Profile:
    """One terrain kind's numbers. Speeds are m/s and are raised to TERRAIN_MIN_SPEED."""
    speed: float = 0.20          # the walk over the tile (the plan's speed if higher)
    boost: bool = True           # IMU nose-up push (climb_profile.py)
    settle_before: float = 1.0   # s standing still before, then until settled
    settle_after: float = 2.0    # s standing still after, then until settled
    retry_backup: float = 0.10   # m backed up before trying again (only when not risen)
    back_speed: float = 0.20


# From the real-dog notes in custom_code.py: troughs needed the longest settle (3-5 s after
# each step in or out); slopes only a short one (1.5 s); blocks have no finding yet.
PROFILES = {
    'terrain_cell': Profile(settle_after=4.0),          # troughs, slats, the pipe tile
    'terrain_triangles': Profile(settle_after=1.5),     # ramps and ledges
    'terrain_blocks': Profile(settle_after=4.0),
}
DEFAULT = Profile()

SETTLE_TILT_DEG = 6.0        # roll and pitch under this ...
SETTLE_STILL_M = 0.015       # ... and moved less than this in 0.5 s, twice in a row
SETTLE_TIMEOUT_S = 10.0      # then carry on anyway (logged): the mission's HANDOVER owns stuck


def profile_for(kind):
    from .obstacle_types import TERRAIN_MIN_SPEED
    p = PROFILES.get(kind, DEFAULT)
    lo = TERRAIN_MIN_SPEED
    return replace(p, speed=max(p.speed, lo), back_speed=max(p.back_speed, lo))


def trim_plan(plan, done):
    """The plan with its first `done` m already walked taken off (segments keep their gait)."""
    out, left = [], max(0.0, done)
    for seg in plan:
        if left >= seg.distance - 1e-3:
            left -= seg.distance
            continue
        out.append(replace(seg, distance=seg.distance - left))
        left = 0.0
    return out


def speed_plan(plan, speed):
    """Every segment at least `speed` (never slower than the plan asked)."""
    return [replace(seg, speed=max(seg.speed, speed)) for seg in plan]


def settle(run, seconds, why):
    """Stand still `seconds`, then until roll and pitch are under SETTLE_TILT_DEG and the body
    is still. Gives up waiting (logged, not an abort) after SETTLE_TIMEOUT_S."""
    if seconds > 0:
        run.stop(seconds)
    limit = math.radians(SETTLE_TILT_DEG)
    t0 = time.monotonic()
    calm = 0
    prev = run.odom_pose()
    while time.monotonic() - t0 < SETTLE_TIMEOUT_S:
        run.stop(0.5)
        r, tilt = run.odom_pose(), run.tilt()
        moved = 0.0 if r is None or prev is None else math.hypot(r[0] - prev[0], r[1] - prev[1])
        prev = r
        tilted = tilt is not None and max(abs(tilt[0]), abs(tilt[1])) > limit
        calm = calm + 1 if not tilted and moved < SETTLE_STILL_M else 0
        if calm >= 2:
            return True
    run.log.warn(f'terrain profile: not settled after {SETTLE_TIMEOUT_S:.0f} s ({why}), '
                 'carrying on')
    return False


def climbed(cm):
    """Did the last try show any climbing: the body up 3 cm+, or pitch/roll 4 deg+ at some
    point (the IMU push's log)? Unknown (no log, no height): True, keep trying as before."""
    prof = getattr(cm, 'last_prof', None)
    lean = None if prof is None else max(prof.peak_pitch, prof.peak_roll)
    try:
        rise = abs(cm.rise())
    except Exception:            # noqa: BLE001
        rise = None
    if lean is None and rise is None:
        return True
    return (lean is not None and lean >= math.radians(4.0)) or (rise is not None and rise >= 0.03)


def may_back_up(run):
    """Backing up is only safe while the body has not risen onto the tile (the stall is at the
    box face, the step edge is ahead of the nose) and it is level (C15)."""
    cm = run.cm
    tilt = run.tilt()
    if tilt is not None and max(abs(tilt[0]), abs(tilt[1])) >= math.radians(6.0):
        return False
    try:
        return bool(cm.below_box()) or (abs(cm.rise()) < 0.04 and not cm.on_box())
    except Exception:            # noqa: BLE001 (no height: don't move backwards)
        return False


def profile_terrain(run):
    """Cross a terrain tile with the climbing profile. Returns once over; raises the crossing
    manager's Retryable (it backs out and varies the next try) when the retry time is spent, or
    Aborted as run_plan does."""
    from .crossing_manager import Retryable
    cm, gh, o = run.cm, run.gh, run.obstacle
    kind = run.kind()
    prof = profile_for(kind)
    plan = speed_plan(run.plan, prof.speed)
    total = sum(seg.distance for seg in plan)
    if total <= 0:
        return
    budget = _f('LITE3_PROFILE_RETRY_S', '90')
    run.log.info(f'terrain profile: {kind} {o.id}, {total:.2f} m at {prof.speed:.2f} m/s in '
                 f'{plan[0].gait}, IMU push {"on" if prof.boost else "off"}, retries for '
                 f'{budget:.0f} s')
    tilt = run.tilt()
    if tilt is None or max(abs(tilt[0]), abs(tilt[1])) < math.radians(18.0):
        # (leaning 18+ the crossing manager refuses to start anyway: no 10 s wait for it,
        # sim A/B G t1)
        settle(run, prof.settle_before, 'before the tile')
    progress, tries, t0 = 0.0, 0, time.monotonic()
    old_force = getattr(cm, 'force_climb_profile', False)
    old_strike = getattr(cm, 'force_strike', False)
    cm.force_climb_profile = prof.boost or old_force
    cm.force_strike = mode() == 'strike' or old_strike
    try:
        while True:
            rest = trim_plan(plan, progress)
            if not rest:
                break
            try:
                cm.run_plan(o, rest, gh, keep_z0=tries > 0, retry_far=True)
                break
            except Retryable as e:
                went = float(getattr(e, 'backout', 0.0) or 0.0)
                progress = min(total, progress + max(0.0, went))
                tries += 1
                spent = time.monotonic() - t0
                if not climbed(cm):
                    # no rise, no lean on the whole try: a wall, not a step (sim A/B 24 Nov, F t1:
                    # a phantom tile track on a wall, 3 profile tries into it in 133 s, 11
                    # collisions). Hand back at once, as without the profile
                    run.log.warn(f'terrain profile: try {tries} stalled with no climb seen '
                                 '(no rise, no lean): not trying again')
                    raise Retryable(str(e), progress)
                if budget > 0 and spent > budget:
                    run.log.warn(f'terrain profile: {tries} tries in {spent:.0f} s: handing '
                                 'back to the crossing manager')
                    if progress > float(cm.p.get('backout_max_dist', 0.6)):
                        from .crossing_manager import Aborted
                        raise Aborted(f'{e}; {progress:.2f} m onto the obstacle after {tries} '
                                      'profile tries, needs a person')
                    raise Retryable(f'{e} (terrain profile: {tries} tries)', progress)
                settle(run, 1.0, f'stall {tries}')
                back = min(prof.retry_backup, progress)
                if back > 0.02 and may_back_up(run):
                    try:
                        cm.drive_straight(back, prof.back_speed, gh, 'BACK_UP',
                                          back / prof.back_speed * 3.0 + 5.0, True, reverse=True)
                        progress -= back
                    except Retryable:
                        progress -= getattr(cm, 'last_along', 0.0)
                    settle(run, 1.0, 'after backing up')
                else:
                    back = 0.0
                run.log.warn(f'terrain profile: try {tries} stalled at {progress:.2f} of '
                             f'{total:.2f} m ({e}); backed up {back:.2f} m, walking at it again')
    finally:
        cm.force_climb_profile = old_force
        cm.force_strike = old_strike
    settle(run, prof.settle_after, 'after the tile')


__all__ = ['PROFILES', 'Profile', 'enabled', 'may_back_up', 'profile_for', 'profile_terrain',
           'settle', 'speed_plan', 'trim_plan']
