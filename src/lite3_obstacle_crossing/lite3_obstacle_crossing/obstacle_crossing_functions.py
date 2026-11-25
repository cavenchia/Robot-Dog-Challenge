"""obstacle_crossing_functions: custom_code with the mid-cell look done by one LiDAR/map scan.

Copy of custom_code.py (2026-11-25). The only change: halfway across a cell, instead of turning
to look in a fixed order (front, right, left, back), it reads all four sides at once from where
it stands (wall / open / unknown, and how far each runs), picks the way on, and turns ONCE to it
(the way in only for a dead end). Tuning.after_turn is a hook called facing the way on, standing
still, before the rest of the cell is crossed.

Then, still standing there, ONE photo names the NEXT obstacle (obstacle_photo.py): a few colour
frames over about 2 s from the compressed colour topic (opened for the moment and closed: no
depth stream), the sharpest compared by ORB features with the reference photos in
Tuning.photo_dir (a folder on the dog; subfolder per type or type_1.jpg). Off while photo_dir is
''. A weak or ambiguous match is "unknown": nothing changes. A named type sets run.next_obstacle
and run.next_gait; the gait is switched at the END of this cell, standing still (never mid-move).
The first terrain cell of a run is not covered (nothing to photograph it from). A photo that
fails never stops the crossing. The photo and its scores are saved to Tuning.photo_log_dir.
The text below is custom_code's.

custom_code: terrain crossings built from the real-dog findings (group 14, 2026-11-20).

Not wired into Caven's mission: his files do not import this one, so the mission behaves exactly
as before. The terrain_auto node (this branch) imports it: it identifies the cell ahead with
terrain_classifier and then runs the matching crossing from here.
To wire it into the mission instead, point the two hooks in terrain.py at it (a change in a pull
request on your own branch for Caven to merge, not an edit to his files):

    from .custom_code import custom_start, custom_terrain

    def TERRAIN_START(cell):
        return custom_start(cell)

    def TERRAIN(run):
        custom_terrain(run)

What the real dog showed, and what each part does about it:

  Troughs (type terrain_cell; also the slats and pipe cells that share it)
    RUG General crosses best but fails while rotating. H-Step is stable while rotating, but the
    dog needs 3 to 5 s to settle after every rotation and after every step into or out of a
    trough. Walking backwards out of the cell in H-Step is allowed (2026-11-20) but risky, so it
    is done slowly. So: H-Step the whole way, the crossing cut into short forward moves with a
    pause after each, no turning while moving, and a settle check (tilt small, body still)
    after every pause before the next move. A stall anywhere on the way over (2026-11-24, caven):
    back up 10 cm slowly (Tuning.retry_backup), settle, and walk at it again, with no limit on
    the tries; this applies to every crossing here (cross_with_retries). Tilt over the limit, a
    dog that will not settle, and a stall while backing up still stop and wait for a person.
    The last forward move is slower.
    CLASH WITH THE TEAM RULES: docs/CONFIRMED_RULES.md C1 and C10 (Caven, 21 Nov) say cross in
    one committed move and never stop straddling an edge, and C4 says troughs use General. The
    pauses on the cell and H-Step here come from your real-dog tests (20 Nov). Tuning.committed=True
    follows the rule (one move to the edge, one for the rest). Take the difference to Caven.

  Slopes (the ramps of the triangles cell)
    RUG General is enough. Forward and rotating moves are kept apart (never an arc).

  Plain tile with a step up (the course base edge, type course_step)
    H-Step works, but changing gait while moving makes the dog fall. step_up_crossing() walks
    in the flat gait to 25 cm before the edge, stands still, switches to H-Step, climbs, and
    pauses. The mission's TERRAIN hook is NOT called for course_step (terrain.TERRAIN_TYPES), so
    only the terrain_auto node uses this one.

The roller cell (a 10 cm cell with a roller 15 cm high across it, 2026-11-24): roller_crossing,
  H-Step set once on the flat before the edge, the same retry loop as every other crossing here.
  Off unless Tuning.roller_cell is True (or run.kind() is 'roller'): the detector can not name it.

Blocks have no finding yet: blocks_crossing is a placeholder (H-Step 0.08 m/s, one committed move,
settle after), like Caven's default. The real triangles cell often reads as terrain_blocks from
the front (names.py), so a slope may arrive on that branch.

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

from . import obstacle_photo
from .terrain import TERRAIN_TYPES, default_start, default_terrain, gait_for_step


@dataclass
class Tuning:
    """Numbers to adjust after each real-dog run."""
    # settling time after a rotation or a step in or out (found on the dog: 3 to 5 s)
    pause: float = 4.0
    trough_gait: str = 'rug_h_step'
    trough_speed: float = 0.08          # m/s, the H-Step speed Caven uses for blocks
    trough_chunk: float = 0.20          # m per move between pauses, once past the edge
    # True: obey the team rule "cross in one committed move, never stop straddling an edge"
    # (docs/CONFIRMED_RULES.md C1, C10): one move to the edge, one for the rest, no pauses on the
    # cell. False keeps the real-dog finding that the dog needs 3-5 s after each step in or out.
    committed: bool = False
    exit_speed: float = 0.05            # m/s for the last forward move (stepping out)
    settle_tilt_deg: float = 6.0        # roll and pitch must be under this before the next move
    settle_still_m: float = 0.015       # and the body must move less than this in 0.5 s
    settle_timeout: float = 10.0        # s to wait for that before giving up (abort)
    back_chunk: float = 0.15            # m per move while backing out of a trough
    back_speed: float = 0.05            # m/s while backing out
    # the cell with the roller on it (2026-11-24): a 10 cm cell with a roller lying across it, its
    # top 15 cm above the cell floor (25 cm above the ground), 0.438 m / 0.45 m from the entry
    # edge. The detector has no type for it (it reads as terrain_triangles or terrain_cell), so
    # set roller_cell = True when the cell in front of the dog is that one (or give run.kind()
    # 'roller', e.g. from a photo classifier). The gait comes from the step height.
    roller_cell: bool = False
    roller_step: float = 0.15
    # a stall anywhere on the way over: back up this far (slowly, then settle) and walk at it
    # again, with no limit on the tries (the Lite3 remote is the emergency stop)
    retry_backup: float = 0.10
    # halfway across a troughs / blocks / slopes cell (not the roller, which is a straight path):
    # stop, settle, read the four sides off the SLAM map at once (side_view), and turn once to
    # the way on. Turns are in bouts of at most 30 deg with a settle between.
    mid_check: bool = True
    mid_cell: float = 1.1               # m, the cell's depth when the track gives no better
    mid_wall_margin: float = 0.25       # a wall within half a cell + this ahead is "a wall"
    wall_skip: float = 0.20             # m ignored in front of the body (the dog itself)
    wall_half_width: float = 0.19       # m either side of the line that must be clear (body 0.4)
    side_exit_margin: float = 0.35      # m past the cell's edge to walk after turning to a side
    look_far: float = 3.0               # m: how far each side is followed to rank the ways on
    front_bias: float = 0.15            # m: straight on wins unless another way is this much longer
    # called as after_turn(run, deg) once the dog faces the way on (deg from the way in, left +),
    # standing still and settled, before the rest of the cell is crossed: where the photo and the
    # obstacle detection go (and an early gait change). None: nothing.
    after_turn: object = None
    # One photo of the next obstacle, taken standing still after the turn (obstacle_photo.py).
    # photo_dir: the reference photos on the dog (subfolder per type, or type_1.jpg ...); '' = off.
    photo_dir: str = ''
    photo_topic: str = '/camera/color/image_raw/compressed'   # compressed: no raw stream
    photo_frames: int = 3               # frames taken over photo_span s, the sharpest is used
    photo_span: float = 2.0
    photo_log_dir: str = '~/obstacle_photo_log'   # the photo used and its scores, to look at later
    # reference type -> gait for it (set standing still at the END of this cell, never on the move)
    photo_gaits: tuple = (('step', 'rug_h_step'), ('block', 'rug_h_step'), ('blocks', 'rug_h_step'))
    photo_set_gait: bool = True
    photo_params: object = None         # obstacle_photo.PhotoParams, None = defaults
    photo_grab: object = None           # callable(run, tuning) -> [BGR frames]; None = the camera
    turn_bout: float = 30.0             # deg per rotation on a cell (rule C2)
    block_gait: str = 'rug_h_step'      # no finding yet for blocks: Caven's default, H-Step
    block_speed: float = 0.08
    # True: H-Step on every cell (slopes too), set once while standing still, never changed on
    # the cell. False: slopes use slope_gait (General) like the first findings.
    all_h_step: bool = True
    slope_gait: str = 'rug_general'
    slope_pause: float = 1.5            # short settle after the slope's forward move
    slope_max_step: float = 0.12        # above this first step (m) General is out of range
    exit_turn_deg: float = 0.0          # turn towards a corner cell's exit after crossing (0=off)
    turn_rate: float = 0.30             # rad/s while rotating in place
    # turns are not held to an exact angle (the body wobbles after a move, so the odometry yaw
    # is only roughly right): stop within turn_tol_deg of the target, and if the turn runs out of
    # time just stand still and carry on instead of aborting
    turn_tol_deg: float = 10.0
    turn_timeout: float = 15.0
    # step-up onto plain tile
    switch_gap: float = 0.25            # m before the edge where the gait is switched (20-30)
    step_gait: str = 'rug_h_step'
    step_speed: float = 0.08
    flat_gait: str = 'flat_slow'


TUNING = Tuning()


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def retryable(run):
    """The Retryable class this run raises: its own when it has one (AutoRun, no ROS needed),
    else the crossing manager's."""
    cls = getattr(run, 'Retryable', None)
    if cls is None:
        from .crossing_manager import Retryable as cls
    return cls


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


def turn_in_place(run, deg, rate=0.30, tol_deg=3.0, timeout=30.0, strict=True):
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
                if not strict:
                    run.log.warn(f'turn of {deg:.0f} deg not exact after {timeout:.0f} s '
                                 f'({math.degrees(err):.0f} deg left): carrying on')
                    return
                run.abort(f'turn of {deg:.0f} deg did not finish in {timeout:.0f} s')
            wz = math.copysign(min(rate, max(0.1, 1.5 * abs(err))), err)
            run.velocity(0.0, 0.0, wz)
        time.sleep(period)
    run.stop()


def wait_settled(run, tuning):
    """Stand still until roll and pitch are small and the body has stopped moving. Aborts if
    that does not happen in settle_timeout s (a person should look at the dog)."""
    limit = math.radians(tuning.settle_tilt_deg)
    t0 = time.monotonic()
    calm = 0
    prev = run.odom_pose()
    while True:
        run.stop(0.5)
        r, tilt = run.odom_pose(), run.tilt()
        moved = 0.0 if r is None or prev is None else math.hypot(r[0] - prev[0], r[1] - prev[1])
        prev = r
        tilted = tilt is not None and max(abs(tilt[0]), abs(tilt[1])) > limit
        calm = calm + 1 if not tilted and moved < tuning.settle_still_m else 0
        if calm >= 2:
            return
        if time.monotonic() - t0 > tuning.settle_timeout:
            run.abort(f'the dog did not settle in {tuning.settle_timeout:.0f} s '
                      f'(tilt over {tuning.settle_tilt_deg:.0f} deg or still moving)')


def stabilise(run, pause, tuning=None):
    """Stand still for `pause` s, then (if tuning is given) wait until the dog is settled."""
    run.stop(pause)
    if tuning is not None:
        wait_settled(run, tuning)


def back_out_slowly(run, origin, tuning, why):
    """Back out of a trough in H-Step in short, slow moves, settling after each, to the pose the
    crossing started from (squared up, before the edge). Then a retry with nothing left for
    the manager to reverse. A stall or too much tilt while backing out needs a person."""
    Retryable = retryable(run)
    x0, y0, yaw0 = origin
    r = run.odom_pose()
    if r is None:
        run.abort(f'{why}; no odometry to back out on, needs a person')
    along = math.cos(yaw0) * (r[0] - x0) + math.sin(yaw0) * (r[1] - y0)
    if along <= 0.05:
        raise Retryable(why, 0.0)
    chunks = chunk_plan(along, 0.0, tuning.back_chunk)
    run.log.warn(f'{why}: backing out {along:.2f} m in {len(chunks)} slow moves')
    stabilise(run, tuning.pause, tuning)
    for i, d in enumerate(chunks):
        run.state(f'BACK_OUT:{i + 1}/{len(chunks)}', 1.0 - (i / len(chunks)))
        try:
            run.cm.drive_straight(d, tuning.back_speed, run.gh, f'BACK_OUT:{i + 1}/{len(chunks)}',
                                  d / tuning.back_speed * 3.0 + 5.0, True, reverse=True)
        except Retryable as e:
            run.abort(f'stalled while backing out ({e}), needs a person')
        stabilise(run, tuning.pause, tuning)
    raise Retryable(f'{why} (backed out in small steps)', 0.0)


def walk_with_pauses(run, chunks, speed, pause, tuning=None, last_speed=None, origin=None,
                     slow_back_out=False):
    """Walk the moves in `chunks` straight ahead, standing still `pause` s after each, and
    waiting for the dog to settle after each when `tuning` is given. The last move uses
    `last_speed` when set.

    A stall within 0.35 m of the end counts as crossed (the manager's own rule). An earlier
    stall is passed on as a retry (the manager backs out in one move), or, with slow_back_out,
    backed out of here in small moves first (needs `origin`, the odom pose it started from)."""
    Retryable = retryable(run)
    total, done = sum(chunks), 0.0
    for i, d in enumerate(chunks):
        name = f'CROSS:{i + 1}/{len(chunks)}'
        run.state(name, done / total if total else 1.0)
        v = last_speed if (last_speed and i == len(chunks) - 1) else speed
        try:
            run.walk(d, v, state=name)
        except Retryable as e:
            went = done + run.walked()
            if went >= total - 0.35:
                run.log.warn(f'{e}: {total - went:.2f} m short of the end, taking it as crossed')
                return
            if slow_back_out and origin is not None and went > 0.05:
                back_out_slowly(run, origin, tuning, str(e))
            raise
        done += d
        stabilise(run, pause, tuning)


def back_up_a_little(run, distance, tuning):
    """Reverse `distance` m straight back, slowly, then stand still until settled. A stall while
    reversing, or too much tilt, needs a person."""
    Retryable = retryable(run)
    if distance <= 0.01:
        return
    try:
        run.cm.drive_straight(distance, tuning.back_speed, run.gh, 'BACK_UP',
                              distance / tuning.back_speed * 3.0 + 5.0, True, reverse=True)
    except Retryable as e:
        run.abort(f'stalled while backing up ({e}), needs a person')
    stabilise(run, tuning.pause, tuning)


def cross_with_retries(run, total, edge, speed, tuning, chunk=float('inf'), last_speed=None,
                       pause=None, settle=True, end_slack=0.35):
    """Walk `total` m straight ahead in moves (first up to `edge` m, then `chunk` m at a time;
    the default chunk is one move), standing still `pause` s after each (and waiting until
    settled when `settle`). The last move uses `last_speed` when set.

    A stall anywhere (including trying to climb onto the cell) backs the dog up
    tuning.retry_backup m (never behind where it started), settles, and walks the rest again,
    with no limit on the tries. A stall within `end_slack` (0.35) m of the end counts as crossed
    (the manager's own rule; 0 when `total` is only the middle of a cell). Too much tilt, a dog that will not settle, and a stall while backing
    up are not retried: they need a person."""
    Retryable = retryable(run)
    pause = tuning.pause if pause is None else pause
    progress, tries = 0.0, 0                 # progress: metres along the crossing from the start
    while True:
        chunks = chunk_plan(total - progress, max(0.0, edge - progress), chunk)
        stalled = False
        for i, d in enumerate(chunks):
            name = f'CROSS:{i + 1}/{len(chunks)}'
            run.state(name, progress / total if total else 1.0)
            v = last_speed if (last_speed and i == len(chunks) - 1) else speed
            try:
                run.walk(d, v, state=name)
            except Retryable as e:
                progress += run.walked()
                if end_slack > 0 and progress >= total - end_slack:
                    run.log.warn(f'{e}: {total - progress:.2f} m short of the end, taking it '
                                 'as crossed')
                    return
                tries += 1
                back = min(tuning.retry_backup, progress)
                run.log.warn(f'try {tries} stalled at {progress:.2f} of {total:.2f} m ({e}): '
                             f'backing up {back:.2f} m and trying again')
                stabilise(run, tuning.pause, tuning)
                back_up_a_little(run, back, tuning)
                progress -= back
                stalled = True
                break
            progress += d
            stabilise(run, pause, tuning if settle else None)
        if not stalled:
            return


def wall_ahead(run, tuning, reach):
    """Is there a wall within `reach` m straight ahead of the dog, on the SLAM map (the same
    free_distance strip the main code uses)? None when there is no map or pose to tell by."""
    m = getattr(run.cm, 'map', None)
    r = run.pose()
    if m is None or r is None:
        return None
    from .explore import Grid, free_distance
    free = free_distance(Grid.from_msg(m), r[0], r[1], r[2], skip=tuning.wall_skip,
                         max_range=reach, half_width=tuning.wall_half_width)
    return free < reach - 1e-6


def turn_by(run, deg, tuning):
    """Rotate `deg` (left +) on the spot in bouts of at most turn_bout deg, a settle pause and
    check after each (rule C2), counting what the odometry yaw says was turned so a short bout
    is made up in the next. Stops within turn_tol_deg; a bout that does not move is not
    repeated for ever."""
    bout = min(tuning.turn_bout, run.max_turn())
    left, tries = deg, 0
    limit = int(abs(deg) // max(bout, 1.0)) + 4
    while abs(left) > tuning.turn_tol_deg and tries < limit:
        tries += 1
        step = math.copysign(min(abs(left), bout), left)
        before = run.odom_pose()
        turn_in_place(run, step, tuning.turn_rate, tol_deg=min(4.0, abs(step) / 2),   # a full bout; the overall stop is turn_tol_deg
                      timeout=tuning.turn_timeout, strict=False)
        stabilise(run, tuning.pause, tuning)
        after = run.odom_pose()
        left -= step if before is None or after is None else \
            math.degrees(wrap(after[2] - before[2]))
    return deg - left


def mid_cell_point(run, total, tuning):
    """How far along the crossing (m from the start) the middle of the cell is, or None when
    there is nothing to check by (switched off, no map or pose, may not turn here, or the middle
    is too near the end to matter)."""
    if not tuning.mid_check or run.max_turn() <= 0:
        return None
    if getattr(run.cm, 'map', None) is None or run.pose() is None:
        return None
    standoff = float(run.cm.p.get('cross_standoff', 0.45))
    cell = min(float(getattr(run.obstacle, 'depth', tuning.mid_cell) or tuning.mid_cell),
               tuning.mid_cell)
    mid = standoff + cell / 2
    return mid if total - mid > 0.30 else None


def side_view(run, tuning, reach):
    """Read the four sides from where the dog stands, no turning: {deg from the way the dog
    faces (0 front, -90 right, 90 left, 180 back): (state, far)}. state is 'wall' (occupied
    within `reach` m), 'unknown' (clear of walls but cells on the way unseen) or 'open' (seen
    free); far is how far the side runs (to look_far). None when there is no map or pose."""
    m = getattr(run.cm, 'map', None)
    r = run.pose()
    if m is None or r is None:
        return None
    from .explore import Grid, free_distance
    g = Grid.from_msg(m)
    H, W = g.data.shape
    out = {}
    for deg in (0.0, -90.0, 90.0, 180.0):
        yaw = r[2] + math.radians(deg)
        free = free_distance(g, r[0], r[1], yaw, skip=tuning.wall_skip, max_range=reach,
                             half_width=tuning.wall_half_width)
        if free < reach - 1e-6:
            state = 'wall'
        else:
            state = 'open'
            d = tuning.wall_skip
            while d <= reach:
                i, j = g.cell(r[0] + d * math.cos(yaw), r[1] + d * math.sin(yaw))
                if not (0 <= i < H and 0 <= j < W) or g.data[i, j] < 0:
                    state = 'unknown'
                    break
                d += g.res
        far = free_distance(g, r[0], r[1], yaw, skip=tuning.wall_skip, max_range=tuning.look_far,
                            half_width=tuning.wall_half_width)
        out[deg] = (state, far)
    return out


def choose_way(view, tuning):
    """Which way on, from side_view: front, right or left that is not a wall, seen-open before
    unseen, then the longest run (straight on wins unless another is front_bias longer), and
    the way in (180) only when the other three are all walls (a dead end). None when every side,
    the way in too, is a wall."""
    order = {0.0: 0, -90.0: 1, 90.0: 2}
    cands = [(d, s, far) for d, (s, far) in view.items() if d != 180.0 and s != 'wall']
    if cands:
        key = lambda c: (0 if c[1] == 'open' else 1,
                         -(c[2] + (tuning.front_bias if c[0] == 0.0 else 0.0)), order[c[0]])
        return min(cands, key=key)[0]
    return 180.0 if view[180.0][0] != 'wall' else None


def find_opening(run, tuning, reach):
    """Standing still in the middle of the cell: read all four sides (side_view), choose the way
    on (choose_way) and turn once to it, in bouts. Returns how far the dog is turned from the way
    in (deg, left +). Walls on all four sides need a person."""
    view = side_view(run, tuning, reach)
    if view is None:
        run.abort('no map or pose to look for a way on in the middle of the cell')
    way = choose_way(view, tuning)
    run.log.info('middle of the cell: ' + ', '.join(
        f'{d:+.0f} deg {s} ({far:.1f} m)' for d, (s, far) in view.items()))
    if way is None:
        run.abort('walls on all four sides in the middle of the cell, needs a person')
    turned = turn_by(run, way, tuning) if abs(way) > 1.0 else 0.0
    run.log.info(f'way on: {way:+.0f} deg from the way in (turned {turned:+.0f})')
    return turned


_REFS = {}


def photo_references(tuning):
    """The reference photos, read once per folder."""
    key = tuning.photo_dir
    if key not in _REFS:
        _REFS[key] = obstacle_photo.load_references(key, tuning.photo_params)
    return _REFS[key]


def photo_next(run, tuning):
    """Standing still and settled, facing the way on: take the photo and name the next obstacle.
    Sets run.next_obstacle (the type, or None for unknown) and run.next_gait (its gait, or None).
    A photo that fails is never fatal: the crossing carries on with what it had."""
    run.next_obstacle = run.next_gait = None
    if not tuning.photo_dir:
        return None
    try:
        refs = photo_references(tuning)
        if not refs:
            run.log.warn(f'no reference photos in {tuning.photo_dir}: not identifying')
            return None
        grab = tuning.photo_grab or (lambda r, t: obstacle_photo.grab_frames(
            r.cm, t.photo_topic, t.photo_frames, t.photo_span,
            callback_group=getattr(r.cm, 'cb', None)))
        frames = grab(run, tuning)
        result = obstacle_photo.identify(frames, refs, tuning.photo_params)
    except Exception as e:                      # no camera, no OpenCV, bad folder: not fatal
        run.log.warn(f'photo not taken or not read ({e}): carrying on without it')
        return None
    if tuning.photo_log_dir:
        obstacle_photo.save_log(tuning.photo_log_dir, frames, result, tag=run.kind())
    if result.kind is None:
        run.log.info(f'next obstacle: unknown ({result.why}); scores {result.scores}')
        return result
    run.next_obstacle = result.kind
    run.next_gait = dict(tuning.photo_gaits).get(result.kind)
    run.log.info(f'next obstacle: {result.kind} {result.scores}, gait {run.next_gait}')
    return result


def cross_cell(run, total, edge, speed, tuning, check=True, **kw):
    """cross_with_retries, but (when `check`, and a map and pose are there) stopping in the
    middle of the cell once stable, reading the four sides, turning once to the way on
    (find_opening), calling tuning.after_turn (photo and detection), and walking out that way."""
    mid = mid_cell_point(run, total, tuning) if check else None
    if mid is None:
        cross_with_retries(run, total, edge, speed, tuning, **kw)
        return
    first = {k: v for k, v in kw.items() if k != 'last_speed'}
    cross_with_retries(run, mid, edge, speed, tuning, end_slack=0.0, **first)
    stabilise(run, tuning.pause, tuning)
    cell = min(float(getattr(run.obstacle, 'depth', tuning.mid_cell) or tuning.mid_cell),
               tuning.mid_cell)
    reach = cell / 2 + tuning.mid_wall_margin
    turned = find_opening(run, tuning, reach)
    photo_next(run, tuning)
    if tuning.after_turn is not None:
        tuning.after_turn(run, turned)
    if abs(turned) < 1.0:
        left = total - mid                          # straight on, the rest of the plan
    else:
        left = cell / 2 + tuning.side_exit_margin   # out of whichever side is open
        run.log.info(f'turned {turned:+.0f} deg on the cell: walking {left:.2f} m out')
    cross_with_retries(run, left, 0.0, speed, tuning, **kw)
    gait = getattr(run, 'next_gait', None)
    if tuning.photo_set_gait and gait and gait != getattr(run.cm, 'current_gait', gait):
        run.log.info(f'next obstacle {run.next_obstacle}: switching to {gait} standing still')
        run.gait(gait)


def exit_turn(run, tuning):
    """Optional: turn towards the way out after crossing, alone, with a pause either side."""
    if tuning.exit_turn_deg <= 0 or run.exit not in ('left', 'right') or run.max_turn() <= 0:
        return
    sign = 1.0 if run.exit == 'left' else -1.0
    deg = min(tuning.exit_turn_deg, run.max_turn())
    run.stop(tuning.pause)
    turn_in_place(run, sign * deg, tuning.turn_rate, tol_deg=tuning.turn_tol_deg,
                  timeout=tuning.turn_timeout, strict=False)
    run.stop(tuning.pause)


def troughs_crossing(run, tuning=TUNING):
    """H-Step all the way, short forward moves, a pause and settle check after each, a slower
    last move. A stall backs up retry_backup m and tries again, without a limit."""
    total = sum(seg.distance for seg in run.plan)
    edge = float(run.cm.p.get('cross_standoff', 0.45))
    if total <= 0:
        return
    run.log.info(f'troughs: {tuning.trough_gait}, {tuning.pause:.0f} s pauses')
    run.gait(tuning.trough_gait)
    cross_cell(run, total, edge, tuning.trough_speed, tuning,
               chunk=float('inf') if tuning.committed else tuning.trough_chunk,
               last_speed=tuning.exit_speed)
    exit_turn(run, tuning)


def roller_crossing(run, tuning=TUNING):
    """The cell with the roller: the gait is chosen by the biggest step (gait_for_step: 15 cm is
    rug_h_step, at its limit) and set ONCE, standing still on the flat before the edge: the 0.61 m
    dog may not fit on a cell with the roller 0.44 m in, so never switch on the cell. Then the
    same short, paused, settled moves as the troughs, with the retry loop (a stall backs up 10 cm
    and tries again, no limit). Nothing here turns while it walks."""
    gait = gait_for_step(tuning.roller_step)
    if gait is None:
        run.abort(f'roller step {tuning.roller_step:.2f} m is beyond the gaits, needs a person')
    total = sum(seg.distance for seg in run.plan)
    edge = float(run.cm.p.get('cross_standoff', 0.45))
    if total <= 0:
        return
    run.log.info(f'roller cell: {gait}, {tuning.pause:.0f} s pauses')
    run.gait(gait)
    cross_with_retries(run, total, edge, tuning.trough_speed, tuning,
                       chunk=float('inf') if tuning.committed else tuning.trough_chunk,
                       last_speed=tuning.exit_speed)
    exit_turn(run, tuning)


def blocks_crossing(run, tuning=TUNING):
    """Placeholder until blocks are tested on the real dog: H-Step at 0.08 m/s in one straight
    committed move, settling after (what Caven's default does). A stall backs up retry_backup m
    and tries again, without a limit."""
    total = sum(seg.distance for seg in run.plan)
    if total <= 0:
        return
    run.gait(tuning.block_gait)
    cross_cell(run, total, 0.0, tuning.block_speed, tuning)
    exit_turn(run, tuning)


def slopes_crossing(run, tuning=TUNING):
    """One straight forward move (RUG General, or H-Step when tuning.all_h_step). Any rotation is
    a separate move, with a pause either side."""
    total = sum(seg.distance for seg in run.plan)
    if total <= 0:
        return
    speed = run.plan[0].speed
    gait = tuning.slope_gait
    if tuning.all_h_step:
        gait = 'rug_h_step'
        speed = min(speed, tuning.step_speed)
    elif run.first_step_height() > tuning.slope_max_step:
        # the first step is beyond General's 12 cm: this is not the gentle ramp side
        gait = 'rug_h_step'
        speed = min(speed, tuning.step_speed)
        run.log.warn(f'slopes: first step {run.first_step_height():.2f} m, using {gait}')
    run.gait(gait)
    cross_cell(run, total, 0.0, speed, tuning, pause=tuning.slope_pause, settle=False)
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
    climb = max(0.0, total - approach)
    if climb > 0:
        cross_with_retries(run, climb, 0.0, tuning.step_speed, tuning)


def custom_start(cell):
    """Where to start: the usual square-up. No finding yet says otherwise."""
    return default_start(cell)


def custom_terrain(run, tuning=TUNING):
    """Cross a terrain cell using what the real dog showed, per kind."""
    kind = run.kind()
    if kind == 'roller' or (tuning.roller_cell and kind in TERRAIN_TYPES):
        roller_crossing(run, tuning)
    elif kind == 'terrain_cell':
        troughs_crossing(run, tuning)
    elif kind == 'terrain_triangles':
        slopes_crossing(run, tuning)
    elif kind == 'terrain_blocks':
        blocks_crossing(run, tuning)
    elif kind == 'course_step':
        step_up_crossing(run, tuning)
    else:
        default_terrain(run)


__all__ = ['Tuning', 'TUNING', 'back_out_slowly', 'back_up_a_little', 'cross_with_retries', 'roller_crossing', 'blocks_crossing', 'chunk_plan', 'retryable', 'custom_start', 'custom_terrain',
           'slopes_crossing', 'stabilise', 'step_up_crossing', 'troughs_crossing',
           'turn_in_place', 'wait_settled', 'walk_with_pauses']
