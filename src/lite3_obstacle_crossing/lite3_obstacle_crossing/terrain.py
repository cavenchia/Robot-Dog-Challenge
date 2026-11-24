"""TERRAIN: the uneven terrain crossing, one function a teammate owns (caven 2026-11-13, Rithika).

Navigation finds a terrain cell (blocks, triangles, troughs and the other low cells) and works
out where it goes on the far side: straight on, or round a 90 deg corner to the left or right.
Two functions here decide the rest:

  TERRAIN_START(cell)  where the dog should stand to start: None for the usual square-up in
                       front of the cell's middle, or your own (x, y, yaw) map pose, e.g. near
                       the inner wall and already angled for a corner cell. Navigation walks
                       there first.
  TERRAIN(run)         gets it from there over the cell to the far side, on any path you like
                       (a tight inner arc on a corner), within the turn rules below. Returns
                       when the body is off the cell, or calls run.retry(...) / run.abort(...).
                       Then navigation takes over again.

Turn rules (caven 2026-11-13): every terrain cell, blocks and triangles included, is crossed with
as little turning as possible, at most 30 deg in total; no turning while a foot is 9 cm+ up a
step. run.arc() checks the 30 deg.

The defaults (TERRAIN_START returns None, TERRAIN runs default_terrain) are the crossing every
training round has used: square up, then the obstacles.yaml plan straight over. See
docs/TERRAIN_FUNCTION.md for the contract and how to test it.
"""

import math
import time

from .stairs import StairsRun

TERRAIN_TYPES = ('terrain_blocks', 'terrain_triangles', 'terrain_cell')
MAX_TURN_DEG = 30.0


def max_turn_deg(kind):
    """The most a crossing of this cell type may turn in total (deg)."""
    return MAX_TURN_DEG if kind in TERRAIN_TYPES else 0.0


class TerrainCell:
    """What TERRAIN_START gets: the cell as navigation sees it, before the dog walks to it."""

    def __init__(self, cm, obstacle):
        self.cm = cm
        self.obstacle = obstacle      # lite3_obstacle_msgs/Obstacle: the terrain track
        self.log = cm.get_logger()

    def kind(self):
        """'terrain_blocks', 'terrain_triangles' or 'terrain_cell' (troughs, slats, pipe)."""
        return self.obstacle.type

    def entry(self):
        """(x, y, yaw) of the middle of the entry edge, yaw pointing into the cell (map)."""
        return self.cm.staging_pose(self.obstacle, 0.0)

    def square_start(self, standoff=None):
        """The usual start: square on, standoff m (default cross_standoff) before the edge."""
        if standoff is None:
            standoff = self.cm.p['cross_standoff']
        return self.cm.staging_pose(self.obstacle, standoff)

    def depth(self):
        """Depth seen from in front (m). Back-to-back cells come as one deeper track."""
        return float(self.obstacle.depth)

    def width(self):
        """Width of the cell's face (m)."""
        return float(getattr(self.obstacle, 'face_width', 0.0) or 0.0)

    def step_height(self):
        return float(self.obstacle.entry_step_height)

    def robot_pose(self):
        """(x, y, yaw) of the dog now (map), or None."""
        return self.cm.robot(self.cm.p['global_frame'])

    def exit_side(self, cell=1.1):
        """Where the way goes on from this cell, read off the SLAM map from the cell's middle:
        'straight', 'left' or 'right' (a 90 deg corner cell), or None (no map, or no way out
        seen). The far wall of a corner cell is within a cell; the open side reaches past it."""
        m = getattr(self.cm, 'map', None)
        if m is None:
            return None
        from .explore import Grid, free_distance
        g = Grid.from_msg(m)
        ex, ey, yaw = self.entry()
        half = min(self.depth(), cell) / 2
        cx, cy = ex + half * math.cos(yaw), ey + half * math.sin(yaw)
        reach = {}
        for side, a in (('straight', 0.0), ('left', math.pi / 2), ('right', -math.pi / 2)):
            reach[side] = free_distance(g, cx, cy, yaw + a, skip=0.0, max_range=2.0,
                                        half_width=0.15)
        open_ = {s: d for s, d in reach.items() if d > cell * 0.75}
        if not open_:
            return None
        if 'straight' in open_:
            return 'straight'
        return max(open_, key=open_.get)


class TerrainRun(StairsRun):
    """What TERRAIN gets: everything StairsRun has (pose, tilt, gait, walk, velocity, stop,
    state, retry, abort), plus the cell's exit side, the custom start it began from, and an
    arc move that keeps to the turn rules."""

    def __init__(self, cm, gh, obstacle, plan, start=None, exit_side=None):
        super().__init__(cm, gh, obstacle, plan)
        self.start = start            # the TERRAIN_START pose it walked to, or None (squared)
        self.exit = exit_side         # 'straight' | 'left' | 'right' | None

    def kind(self):
        return self.obstacle.type

    def max_turn(self):
        """The most this crossing may turn in total (deg): 30 on every terrain cell."""
        return max_turn_deg(self.kind())

    def arc(self, distance, speed, turn_deg, timeout=None, stall_time=4.0, state='CROSS:ARC'):
        """Walk `distance` m forward at `speed` m/s while turning `turn_deg` (left +) evenly
        along the way, on odometry. Raises ValueError for a turn the rules forbid, Retry on a
        stall or timeout, Abort on too much tilt."""
        if abs(turn_deg) > self.max_turn() + 1e-6:
            raise ValueError(f'{turn_deg:.0f} deg turn on {self.kind()}: at most '
                             f'{self.max_turn():.0f} deg allowed')
        cm, p = self.cm, self.cm.p
        if timeout is None:
            timeout = distance / max(speed, 0.02) * p['cross_timeout_factor'] \
                + p['cross_timeout_extra']
        wz = math.radians(turn_deg) * speed / max(distance, 0.01)
        period = 1.0 / p['cmd_rate']
        max_tilt = math.radians(p['max_tilt_deg'])
        r0 = self.odom_pose()
        if r0 is None:
            self.abort('no odometry')
        t0 = best_t = time.monotonic()
        prev, went, best = r0, 0.0, 0.0
        cm.last_along = 0.0
        self.state(state)
        while went < distance:
            self.velocity(speed, 0.0, wz)
            time.sleep(period)
            r = self.odom_pose()
            now = time.monotonic()
            if r is None:
                continue
            went += math.hypot(r[0] - prev[0], r[1] - prev[1])
            prev = r
            cm.last_along = went
            if went > best + 0.02:
                best, best_t = went, now
            tilt = self.tilt()
            if tilt is not None and max(abs(tilt[0]), abs(tilt[1])) > max_tilt:
                self.stop()
                self.abort(f'tilt over {p["max_tilt_deg"]} deg on the arc')
            if now - best_t > stall_time or now - t0 > timeout:
                self.stop()
                self.retry(f'arc stalled at {went:.2f} m', went)
        self.stop()


def default_start(cell):
    """The usual start: None, so navigation squares up in front of the cell as before."""
    return None


def default_terrain(run):
    """The crossing every training round has used: the obstacles.yaml plan straight over,
    segment by segment, with crossing_manager's stall, tilt and short-of-the-end rules."""
    run.cm.run_plan(run.obstacle, run.plan, run.gh)


# --- an example to start from (not used unless you call it) -----------------------------

def inner_corner_start(cell, shift=0.2, angle_deg=15.0):
    """Example start for a corner cell: shift m towards the inner wall and already angled
    angle_deg towards the way out, cross_standoff before the edge. None (square up as usual)
    on straight cells."""
    side = cell.exit_side()
    if side not in ('left', 'right'):
        return None
    sign = 1.0 if side == 'left' else -1.0
    x, y, yaw = cell.square_start()
    x -= sign * shift * math.sin(yaw)
    y += sign * shift * math.cos(yaw)
    return x, y, yaw + sign * math.radians(angle_deg)


def inner_arc_terrain(run, turn_deg=None):
    """Example crossing for inner_corner_start: the plan's distance in its first gait, turning
    towards the way out (30 deg, the most allowed) evenly along it. The default plan when it
    started square or the cell goes straight on."""
    if run.start is None or run.exit not in ('left', 'right') or run.max_turn() <= 0:
        return default_terrain(run)
    if turn_deg is None:
        turn_deg = run.max_turn()
    sign = 1.0 if run.exit == 'left' else -1.0
    run.gait(run.plan[0].gait)
    run.arc(sum(seg.distance for seg in run.plan), run.plan[0].speed, sign * turn_deg)


def TERRAIN_START(cell):
    """Where to start crossing this cell: None for the usual square-up, or an (x, y, yaw) map
    pose of your own (cell.entry(), cell.exit_side() and cell.square_start() help).

    Teammates: replace the body below. Keep default_start(cell) as the fallback until yours
    works in the sim and on the dog."""
    return default_start(cell)


# --- gait by the biggest step (2026-11-24) -----------------------------------------------
# Choose the gait by the highest single step the feet must climb, not by the cell's name: a
# 10 cm cell with a roller on it is a "low" cell with a 15 cm step in it.
GENERAL_MAX_STEP_M = 0.12       # rug_general's limit (obstacles.yaml comments)
H_STEP_MAX_STEP_M = 0.15        # rug_h_step's limit (README: the 15 cm stairs are right at it)


def gait_for_step(step_m):
    """'rug_general' up to 12 cm, 'rug_h_step' up to 15 cm, None above 15 cm: not for an
    automatic crossing (a person decides)."""
    if step_m <= GENERAL_MAX_STEP_M + 1e-9:
        return 'rug_general'
    if step_m <= H_STEP_MAX_STEP_M + 1e-9:
        return 'rug_h_step'
    return None


def largest_step(heights):
    """The biggest rise (m) between neighbouring samples of a height profile along the dog's
    line, starting from the floor it stands on (0). `heights` are metres above that floor, in
    order, None where the camera saw nothing (skipped: the rise is then taken from the last
    known height, so a gap can hide a step but never invents one). Falls are not steps."""
    last, best = 0.0, 0.0
    for h in heights:
        if h is None:
            continue
        best = max(best, h - last)
        last = h
    return best


# --- the roller cell (2026-11-24) ------------------------------------------------------
# A 10 cm cell with a roller lying across it: the roller's top is 25 cm above the ground, 15 cm
# above the cell floor, so the biggest step is 15 cm: rug_h_step, at its limit. Its near side is
# 0.438 m (the other end: 0.45 m) from the cell's entry edge. The dog (0.61 m long) may not be
# able to stand wholly on the cell before its front feet reach the roller, so the gait is
# switched ONCE, standing still on the flat before the edge (never on the cell, never moving),
# and the crossing is H-Step the whole way in custom_code's paused, settled moves.
# Set ROLLER_CELL = True when the cell in front of the dog is the roller cell: the detector has
# no type for it (it reads as terrain_triangles or terrain_cell), so this is NOT guessed.
ROLLER_CELL = False
ROLLER_STEP_M = 0.15            # roller top above the cell floor


def roller_terrain(run, tuning=None):
    """H-Step over the cell with the roller, using custom_code's crossing moves: short forward
    moves, a pause and settle check after each, a slow last move. A stall on the cell backs
    out in small slow steps (H-Step reverse is risky) to the start pose, settles, and walks at
    it again, with no limit: the operator stops it (the Lite3 remote is the emergency stop,
    or cancel / manual override). Too much tilt, a dog that will not settle, or a stall while
    backing out still end the crossing and wait for a person. Moves are one thing at a time:
    nothing here turns while it walks."""
    from .custom_code import TUNING, chunk_plan, retryable, stabilise, walk_with_pauses
    tuning = tuning or TUNING
    Retryable = retryable(run)
    gait = gait_for_step(ROLLER_STEP_M)
    if gait is None:
        run.abort(f'roller step {ROLLER_STEP_M:.2f} m is beyond the gaits, needs a person')
    total = sum(seg.distance for seg in run.plan)
    edge = float(run.cm.p.get('cross_standoff', 0.45))
    chunks = chunk_plan(total, edge, total if tuning.committed else tuning.trough_chunk)
    if not chunks:
        return
    run.log.info(f'roller cell: {gait}, {len(chunks)} moves, {tuning.pause:.0f} s pauses')
    run.gait(gait)                        # standing still on the flat, before the edge
    tries = 0
    while True:
        tries += 1
        origin = run.odom_pose()
        try:
            walk_with_pauses(run, chunks, tuning.trough_speed, tuning.pause, tuning=tuning,
                             last_speed=tuning.exit_speed, origin=origin, slow_back_out=True)
            return
        except Retryable as e:
            run.log.warn(f'roller try {tries} failed ({e}): trying again from the start pose')
            stabilise(run, tuning.pause, tuning)


def TERRAIN(run):
    """Cross the cell. Called at the TERRAIN_START pose (or squared up at the usual crossing
    start when that returned None), in the flat gait; return once the body is off the far side,
    or call run.retry(...) / run.abort(...).

    Teammates: replace the body below with your own crossing. Keep default_terrain(run) as
    the fallback until yours passes in the sim and on the dog."""
    if ROLLER_CELL:
        return roller_terrain(run)
    default_terrain(run)


__all__ = ['TERRAIN', 'roller_terrain', 'ROLLER_CELL', 'gait_for_step', 'largest_step', 'TERRAIN_START', 'TerrainCell', 'TerrainRun', 'TERRAIN_TYPES',
           'default_start', 'default_terrain', 'inner_corner_start', 'inner_arc_terrain',
           'max_turn_deg']
