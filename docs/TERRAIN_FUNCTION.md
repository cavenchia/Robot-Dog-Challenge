# The TERRAIN functions

Owner: Rithika (uneven terrain). Asked for by caven, 2026-11-13.

> 24 Nov: the hooks below are still called by the crossing manager. Since then the real course
> uses raised box tiles (`LITE3_BOX_TILES`, rugged General step-ups, every terrain at least
> 0.20 m/s via `LITE3_TERRAIN_MIN_SPEED`), and the safety rules (no back-off/side step near a
> measured step edge, 30 deg turn bouts, settle before and after height changes) are in
> [CONFIRMED_RULES.md](CONFIRMED_RULES.md). Those win where this page differs.

Most of the course is terrain cells, so most of the run's time and most of its falls are on
them. Turning on terrain is slow and risky, so it should be kept to a minimum. So the
crossing gets two functions, both in
[`src/lite3_obstacle_crossing/lite3_obstacle_crossing/terrain.py`](../src/lite3_obstacle_crossing/lite3_obstacle_crossing/terrain.py):

- `TERRAIN_START(cell)` says **where the dog starts**. Return `None` for the usual square-up in
  front of the middle of the cell, or your own `(x, y, yaw)` map pose, for example near the
  inner wall and already angled on a corner cell. Navigation walks there instead.
- `TERRAIN(run)` gets the dog **from there to the far side**, on any path you like within the
  turn rules, such as a tight inner arc round a corner.

That file is yours: change these two functions, add helpers next to them, and leave the rest of
the stack alone.

## Where it sits

```
mission_runner  (explores, finds a terrain cell on the way)
  └─ /cross_obstacle action ─> crossing_manager.attempt()
        0. TERRAIN_START(cell)  <── your function: None, or a start pose
           pose  → Nav2 there, face its yaw, SLAM paused, stand still ─┐
           None  → 1. Nav2 to the pre-stage spot                       │
                   2. square-up on the live track (SLAM paused)        │
                   3. walk in to cross_standoff (0.45 m), stand still  │
        4. TERRAIN(run)         <── your function  <───────────────────┘
        5. next cell straight on (square-up path only), stand, flat gait, SLAM back on
  <─ result to mission_runner, which walks on
```

If Nav2 can't reach your start pose, or `TERRAIN_START` raises, the manager falls back to the
usual square-up and still calls `TERRAIN`, with `run.start` set to `None`.

## Turn rules

caven, 2026-11-13: blocks, triangles, troughs and the other uneven cells are all terrain cells,
and the same rule holds on every one of them: **turn as little as possible, at most 30° in
total while on the cell**. `run.arc()` refuses a bigger turn. Never turn while a foot is 9 cm or
more up a step (the stairs are walked straight). Angling the start pose before the cell is
fine on every cell type. It isn't a turn on the terrain.

## The contract

**`TERRAIN_START(cell)`** is called before the dog walks to the cell. It must return quickly
and must not move the dog. `cell` gives you:

| Call | What it is |
|---|---|
| `cell.kind()` | `terrain_blocks`, `terrain_triangles` or `terrain_cell` |
| `cell.entry()` | `(x, y, yaw)` of the middle of the entry edge, yaw pointing into the cell |
| `cell.square_start(standoff=None)` | the usual start, 0.45 m (`cross_standoff`) before the edge |
| `cell.exit_side()` | where the way goes on, from the SLAM map: `'straight'`, `'left'`, `'right'` or `None` |
| `cell.depth()`, `cell.width()`, `cell.step_height()` | from the track. Back-to-back cells come as one deeper track |
| `cell.robot_pose()` | where the dog is now |

**When `TERRAIN(run)` is called**

- The dog stands still at your start pose, or squared up 0.45 m before the edge.
- It is in the flat gait (`flat_slow`).
- SLAM is paused, so the map frame won't jump under you.

**What it must do**

- Get the body off the far side of the cell, then **return**. Any gait is fine: the manager
  stands still and switches back to the flat gait itself.
- **Or** give up:
  - `run.retry("why", went_in)`: the manager backs out `went_in` metres and tries again (from
    `TERRAIN_START` again), up to its retry limit. Then it hands back to the mission.
  - `run.abort("why")`: give up on this cell for good.
- Never swallow the exceptions the `run` moves raise (cancel, manual override, tilt). Let them
  through. Any other error in your code gives up on the cell (an abort), and doesn't crash the
  node.

## What `run` gives you

Everything the STAIRS run has (see [STAIRS_FUNCTION.md](STAIRS_FUNCTION.md#what-run-gives-you)):
`gait`, `walk`, `walked`, `velocity`, `stop`, `pose`, `odom_pose`, `tilt`, `state`, `retry`,
`abort`, `run.obstacle`, `run.plan`, `run.cm`, `run.log`. Plus:

| Call | What it does |
|---|---|
| `run.arc(distance, speed, turn_deg)` | Walk `distance` m on odometry, turning `turn_deg` (left +) evenly along it. Checks the turn rules, stalls (a retry) and tilt (an abort). |
| `run.kind()`, `run.max_turn()` | The cell type, and the most it may turn (30°). |
| `run.start` | Your `TERRAIN_START` pose, or `None` if it squared up. |
| `run.exit` | `cell.exit_side()` at the start of the crossing. |

`run.plan` is the default plan: segments from `config/obstacles.yaml`, already cut short of a
wall straight ahead of the start. Its distances assume a start 0.45 m before the edge.

## The defaults (today's crossing)

`TERRAIN_START` returns `default_start(cell)`, which is `None`. `TERRAIN` runs
`default_terrain(run)`, the `obstacles.yaml` plan straight over in RUG General at 0.12 m/s,
with the manager's stall, tilt and "stalled within 35 cm of the end = crossed" rules. Nothing
changes until you edit them.

There is a worked example in the file, not switched on: `inner_corner_start` starts 0.2 m
towards the inner wall and 15° angled on a corner cell (any terrain type). `inner_arc_terrain`
then arcs the remaining 30° in the plan's gait. Straight cells keep the default. To try it:

```python
def TERRAIN_START(cell):
    return inner_corner_start(cell)

def TERRAIN(run):
    inner_arc_terrain(run)
```

Results of a Gazebo run with the example on the fixed course are in `notes/sim_rounds.md`
(2026-11-13). Tune `shift`, `angle_deg` and the arc on the real cells: how far round the dog
can get before the far wall, and whether the hind legs clip the inner wall's corner.

## Testing it

1. **Unit test, no ROS:** `python3 -m pytest src/lite3_obstacle_crossing/test/test_terrain.py`.
   The fake manager moves a point dog on odometry, so you can check that your arcs end where you
   expect. It also has a map test for `exit_side`.
2. **Gazebo with the full stack:** the fixed course has corner terrain cells:
   ```bash
   ros2 run lite3_gazebo_sim practice --nav nav2 \
       --scenario src/lite3_gazebo_sim/courses/curtain_shortcut_4x6.yaml
   ```
   In the log, look for `TERRAIN_START: own start`, `CROSS:ARC`, the cells crossed and the
   collisions in the practice score. Then try the training seeds in
   `/mnt/project-files/sim_batches/challenge/4x6b_boards/seeds/`. Gazebo doesn't simulate
   the legs. It tests the path, the timing and the walls, not slipping on the slats.
3. **On the dog:** a single corner cell first, with a helper on the override. Record a rosbag of
   every try (docs/ROBOT_BRINGUP.md), and compare the time on the cell with the default.

## Workflow

Push to your own branch (for example `rithika/terrain`) and open a PR. caven merges. Keep your
changes inside `terrain.py` (plus tests), so they don't clash with the navigation work in
`crossing_manager.py` and `mission_runner.py` that happens every day.
