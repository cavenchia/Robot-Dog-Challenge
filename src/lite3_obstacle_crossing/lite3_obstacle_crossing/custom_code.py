"""custom_code: terrain crossings built from the real-dog findings (group 14, 2026-11-20).

NOT wired in. Nothing imports this file, so the build and the mission behave exactly as before.
To try it, point the two hooks in terrain.py at it (a change in a pull request on your own
branch for Caven to merge, not an edit to his files):

    from .custom_code import custom_start, custom_terrain

    def TERRAIN_START(cell):
        return custom_start(cell)

    def TERRAIN(run):
        custom_terrain(run)

What the real dog showed, and what each part does about it:

  Troughs (type terrain_cell; also the slats and pipe cells that share it)
    RUG General crosses best but fails while rotating. H-Step is stable while rotating, but the
    dog needs 3 to 5 s to settle after every rotation and after every step into or out of a
    trough. It cannot walk backwards out of the cell in H-Step. So: H-Step the whole way, the
    crossing cut into short forward moves with a pause after each, no turning while moving,
    and no back-out once on the cell (the manager would reverse in the same gait).

  Slopes (the ramps of the triangles cell)
    RUG General is enough. Forward and rotating moves are kept apart (never an arc).

  Plain tile with a step up (the course base edge, type course_step)
    H-Step works, but changing gait while moving makes the dog fall. step_up_crossing() walks
    in the flat gait to 25 cm before the edge, stands still, switches to H-Step, climbs, and
    pauses. The TERRAIN hook is NOT called for course_step (see terrain.TERRAIN_TYPES), so this
    one stays unused until the crossing manager routes that type here.

Blocks have no finding yet and use Caven's default crossing. Note that the real triangles cell
often reads as terrain_blocks from the front (names.py), so a slope may arrive on that branch.

Limits you should know:
  * walk() checks for a wall at the nose only after 0.3 m of one drive. Moves shorter than that
    skip the check. The plan is already cut short of a wall straight ahead of the start, so
    straight cells are covered, but a cell with an unmapped wall near the end is not.
  * The turn rules still apply: at most 30 degrees in total on a cell, and never while a foot
    is 9 cm or more up a step.
"""

import math
import time
from dataclasses import dataclass

from .terrain import default_start, default_terrain


@dataclass
class Tuning:
    """Numbers to adjust after each real-dog run."""
    # settling time after a rotation or a step in or out (found on the dog: 3 to 5 s)
    pause: float = 4.0
    trough_gait: str = 'rug_h_step'
    trough_speed: float = 0.08          # m/s, the H-Step speed Caven uses for blocks
    trough_chunk: float = 0.20          # m per move between pauses, once past the edge
    slope_gait: str = 'rug_general'
    slope_pause: float = 1.5            # short settle after the slope's forward move
    slope_max_step: float = 0.12        # above this first step (m) General is out of range
    exit_turn_deg: float = 0.0          # turn towards a corner cell's exit after crossing (0=off)
    turn_rate: float = 0.30             # rad/s while rotating in place
    # step-up onto plain tile
    switch_gap: float = 0.25            # m before the edge where the gait is switched (20-30)
    step_gait: str = 'rug_h_step'
    step_speed: float = 0.08
    flat_gait: str = 'flat_slow'


TUNING = Tuning()


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def chunk_plan(total, edge, chunk):
    """Split `total` m of forward travel into moves: first up to the cell's edge (`edge` m from
    the start), then `chunk` m at a time. The last move takes whatever is left."""
    out, left = [], max(0.0, total)
    first = min(edge, left)
    if first > 1e-3:
        out.append(first)
        left -= first
    while left > 1e-3:
        d = min(chunk, left)
        if left - d < 0.05:             # no sliver of a move at the end
            d = left
        out.append(d)
        left -= d
    return out


def turn_in_place(run, deg, rate=0.30, tol_deg=3.0, timeout=30.0):
    """Rotate on the spot by `deg` (left +) with no forward motion, on odometry yaw. Refuses a
    turn the rules forbid, aborts on too much tilt or a stalled turn. Stands still afterwards."""
    if abs(deg) > run.max_turn() + 1e-6:
        raise ValueError(f'{deg:.0f} deg turn on {run.kind()}: at most '
                         f'{run.max_turn():.0f} deg allowed')
    r0 = run.odom_pose()
    if r0 is None:
        run.abort('no odometry for the turn')
    target = wrap(r0[2] + math.radians(deg))
    period = 1.0 / run.cm.p['cmd_rate']
    max_tilt = math.radians(run.cm.p['max_tilt_deg'])
    t0 = time.monotonic()
    run.state('CROSS:TURN')
    while True:
        r = run.odom_pose()
        if r is not None:
            err = wrap(target - r[2])
            if abs(err) < math.radians(tol_deg):
                break
            tilt = run.tilt()
            if tilt is not None and max(abs(tilt[0]), abs(tilt[1])) > max_tilt:
                run.stop()
                run.abort('tilt over the limit while turning')
            if time.monotonic() - t0 > timeout:
                run.stop()
                run.abort(f'turn of {deg:.0f} deg did not finish in {timeout:.0f} s')
            wz = math.copysign(min(rate, max(0.1, 1.5 * abs(err))), err)
            run.velocity(0.0, 0.0, wz)
        time.sleep(period)
    run.stop()


def walk_with_pauses(run, chunks, speed, pause, can_back_out):
    """Walk the moves in `chunks` straight ahead, standing still `pause` s after each.

    A stall within 0.35 m of the end counts as crossed (the manager's own rule). A stall
    earlier is passed on as a retry when nothing is gained yet, or when the gait can back out;
    otherwise it is an abort for a person, because the manager's back-out reverses in the
    crossing gait."""
    from .crossing_manager import Retryable
    total, done = sum(chunks), 0.0
    for i, d in enumerate(chunks):
        run.state(f'CROSS:{i + 1}/{len(chunks)}', done / total if total else 1.0)
        try:
            run.walk(d, speed, state=f'CROSS:{i + 1}/{len(chunks)}')
        except Retryable as e:
            went = done + run.walked()
            if went >= total - 0.35:
                run.log.warn(f'{e}: {total - went:.2f} m short of the end, taking it as crossed')
                return
            if not can_back_out and went > 0.05:
                run.abort(f'{e}; {went:.2f} m on the cell and this gait cannot walk backwards, '
                          'needs a person')
            raise
        done += d
        run.stop(pause)


def exit_turn(run, tuning):
    """Optional: turn towards the way out after crossing, alone, with a pause either side."""
    if tuning.exit_turn_deg <= 0 or run.exit not in ('left', 'right') or run.max_turn() <= 0:
        return
    sign = 1.0 if run.exit == 'left' else -1.0
    deg = min(tuning.exit_turn_deg, run.max_turn())
    run.stop(tuning.pause)
    turn_in_place(run, sign * deg, tuning.turn_rate)
    run.stop(tuning.pause)


def troughs_crossing(run, tuning=TUNING):
    """H-Step all the way, short forward moves, a pause after each, never backing out."""
    total = sum(seg.distance for seg in run.plan)
    edge = float(run.cm.p.get('cross_standoff', 0.45))
    chunks = chunk_plan(total, edge, tuning.trough_chunk)
    if not chunks:
        return
    run.log.info(f'troughs: {tuning.trough_gait}, {len(chunks)} moves, {tuning.pause:.0f} s '
                 'pauses')
    run.gait(tuning.trough_gait)
    walk_with_pauses(run, chunks, tuning.trough_speed, tuning.pause, can_back_out=False)
    exit_turn(run, tuning)


def slopes_crossing(run, tuning=TUNING):
    """RUG General in one straight forward move. Any rotation is a separate move."""
    total = sum(seg.distance for seg in run.plan)
    if total <= 0:
        return
    speed = run.plan[0].speed
    gait = tuning.slope_gait
    if run.first_step_height() > tuning.slope_max_step:
        # the first step is beyond General's 12 cm: this is not the gentle ramp side
        gait = 'rug_h_step'
        speed = min(speed, tuning.step_speed)
        run.log.warn(f'slopes: first step {run.first_step_height():.2f} m, using {gait}')
    run.gait(gait)
    walk_with_pauses(run, [total], speed, tuning.slope_pause, can_back_out=True)
    exit_turn(run, tuning)


def step_up_crossing(run, tuning=TUNING):
    """Plain tile with a step up: flat gait to switch_gap before the edge, stand still, switch
    to H-Step, climb, pause. Never switches gait while moving."""
    total = sum(seg.distance for seg in run.plan)
    standoff = float(run.cm.p.get('cross_standoff', 0.45))
    approach = max(0.0, standoff - tuning.switch_gap)
    if approach > 0.02:
        run.gait(tuning.flat_gait)
        run.walk(approach, float(run.cm.p.get('approach_speed', 0.10)), state='CROSS:APPROACH')
        run.stop(1.0)
    run.gait(tuning.step_gait)          # stands still before and after the switch
    walk_with_pauses(run, [max(0.0, total - approach)], tuning.step_speed, tuning.pause,
                     can_back_out=True)


def custom_start(cell):
    """Where to start: the usual square-up. No finding yet says otherwise."""
    return default_start(cell)


def custom_terrain(run, tuning=TUNING):
    """Cross a terrain cell using what the real dog showed, per kind."""
    kind = run.kind()
    if kind == 'terrain_cell':
        troughs_crossing(run, tuning)
    elif kind == 'terrain_triangles':
        slopes_crossing(run, tuning)
    else:
        default_terrain(run)


__all__ = ['Tuning', 'TUNING', 'chunk_plan', 'custom_start', 'custom_terrain', 'slopes_crossing',
           'step_up_crossing', 'troughs_crossing', 'turn_in_place', 'walk_with_pauses']
