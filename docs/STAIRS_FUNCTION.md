# The STAIRS function

Owner: Iyaad (stairs). Asked for by caven, 2026-11-13.

The stairs are worth 20 points, and a dog that tips on them ends the run. The rest of the stack
finds the stairs and lines the dog up in front of them. One function then gets it over:
`STAIRS(run)` in
[`src/lite3_obstacle_crossing/lite3_obstacle_crossing/stairs.py`](../src/lite3_obstacle_crossing/lite3_obstacle_crossing/stairs.py).
That file is yours: change `STAIRS`, add helpers next to it, and leave the rest of the
stack alone.

## Where it sits

```
mission_runner  (explores, finds the stairs track)
  └─ /cross_obstacle action ─> crossing_manager.attempt()
        1. Nav2 to the pre-stage spot in front of the stairs
        2. square-up on the live stairs track (SLAM paused from here)
        3. walk in to cross_standoff (0.45 m) from the first step, stand still
        4. STAIRS(run)        <── your function
        5. next cell straight on (if any), stand, back to the flat gait, SLAM back on
  <─ result to mission_runner, which carries on exploring / heads for the exit
```

## The contract

**When `STAIRS(run)` is called**

- The dog stands still, squared up on the stairs: facing straight up them, centred on their
  entry, with its body centre 0.45 m (`cross_standoff`) in front of the first step edge.
- It is in the flat gait (`flat_slow`).
- SLAM is paused, so the map frame won't jump under you.

**What it must do**

- Get the body over the stairs, wherever the crossing should end (past the top, or down the far
  side), then **return**. Leave the dog standing on its feet. Any gait is fine: the manager stands
  still and switches back to the flat gait itself.
- **Or** give up:
  - `run.retry("why", went_in)`: this try failed but the dog can try again. The manager backs out
    `went_in` metres, lines up again and calls `STAIRS` once more, up to its retry limit. After
    that it hands back to the mission, which may come back to the stairs later.
  - `run.abort("why")`: give up on these stairs for good. Use it when the dog is too far up to
    back down safely, or it's unsafe to go on.
- Never swallow the exceptions the `run` moves raise (cancel, manual override, tilt). Let them
  through.

**After it returns** the manager stands, goes back to the flat gait, turns SLAM back on and
reports success. The mission resumes on its own; you don't call anything.

## What `run` gives you

| Call | What it does |
|---|---|
| `run.gait(name)` | Switch gait: `rug_h_step` (H-Step, up to 15 cm), `rug_general`, `rug_grip`, `flat_slow`, `flat_medium` (codes in `config/obstacles.yaml`). Stands still before and after. |
| `run.walk(distance, speed, timeout=None, check_tilt=True)` | Walk straight on odometry. Raises a retry on a stall or timeout (`run.walked()` = how far it got), and an abort past `max_tilt_deg` (35°). |
| `run.velocity(vx, vy, wz)` / `run.stop(seconds)` | Raw velocity commands, for your own control loop. Send at about 20 Hz. |
| `run.pose()` / `run.odom_pose()` | `(x, y, yaw)` in the map / odom frame. |
| `run.tilt()` | `(roll, pitch)` in radians from the IMU. |
| `run.first_step_height()`, `run.depth()` | From the stairs track. The depth is a lower bound, because the far side is hidden. |
| `run.obstacle`, `run.plan` | The raw track message, and the default plan (segments from `config/obstacles.yaml`). |
| `run.state(name, progress)` | Shown on `/crossing_manager/state` (for logs and rosbags). |
| `run.log.info(...)` | Logging. |
| `run.retry(why, went_in)`, `run.abort(why)` | The two ways to give up (see above). |

`run.cm` is the whole crossing manager node if you need more. Read from it, but don't rewire it.

## The default (today's crossing)

`default_stairs(run)` runs the plan from `config/obstacles.yaml`. That is one straight pass
in H-Step at 0.10 m/s, long enough for the back legs to clear (`min_depth` 0.50 +
`robot_length`/2 + `exit_margin` 0.35). It uses the manager's stall and tilt checks, and its
"stalled within 35 cm of the end = crossed" rule. `STAIRS` calls it as it stands, so nothing
changes until you edit it. Keep it as your fallback while you build yours, for example:

```python
def STAIRS(run):
    if not USE_MINE:
        return default_stairs(run)
    run.gait('rug_h_step')
    run.state('CROSS:STAIRS_UP')
    ...
```

Ideas worth trying (from the training rounds and the lab): a slower first metre, checking
pitch before the top, pausing on the top tread, and walking down slower than up.

## Testing it

1. **Unit test, no ROS:** `python3 -m pytest src/lite3_obstacle_crossing/test/test_stairs.py`.
   Add your own tests there with the fake manager.
2. **Quick sim (kinematic, no Gazebo):** stairs only, approach, square-up, then your `STAIRS`:
   ```bash
   colcon build --symlink-install && source install/setup.bash
   ros2 launch lite3_crossing_sim sim_scenario.launch.py \
       scenario:=$(ros2 pkg prefix lite3_crossing_sim)/share/lite3_crossing_sim/config/scenario_stairs.yaml
   ```
   Watch `ros2 topic echo /crossing_manager/state`. `MISSION COMPLETE` in the log means it crossed.
   This sim checks the logic and timing. It does not test the legs.
3. **Gazebo with the full stack:** `ros2 run lite3_gazebo_sim practice --scenario
   src/lite3_crossing_sim/config/scenario_stairs.yaml --nav nav2`, then the full course
   `src/lite3_gazebo_sim/courses/curtain_shortcut_4x6.yaml`. The practice score says whether
   the stairs were crossed.
4. **On the dog:** record a rosbag of every try (docs/ROBOT_BRINGUP.md). Only real legs show
   tipping.

## Workflow

Push to your own branch (for example `iyaad/stairs`) and open a PR. caven merges. Keep your
changes inside `stairs.py` (plus tests), so they don't clash with the navigation work going on
in `crossing_manager.py` and `mission_runner.py` every day.

## AI gait (course staff, 2026-11-17)

The course allows the manufacturer's AI gait **only for the stairs**: switch in at most 1 cell
before and back out at most 1 cell after. Every other cell must be crossed in REG/RUG gaits, and
points scored in AI anywhere else don't count. Only **Enter AI** (`0x21010528`) and **Exit AI**
(`0x2101052B`) may be sent, by command. The AI sub-modes (jump, other stunts) are banned and can
wreck the robot: never use them, on the remote either. AI must be unlocked per robot by the TA.

`stairs.py` has it (based on Iyaad's `iyaad/stairs` version). **On by default on the real dog**
(caven 2026-11-20: `robot.launch.py` / `obstacle_crossing.launch.py` `stairs_ai` default true;
`stairs_ai:=false` crosses the stairs in REG/RUG). The node's own default stays false, so the
sims, which can't simulate AI, still cross the stairs in H-Step.

1-cell rule, enforced twice:
- STAIRS enters AI only within 0.9 m of the first step (it is called at 0.45 m) and walks at
  most `min(2.3, distance to the first step + 2 x 1.02 - 0.1)` m in AI, so AI is off inside the
  cell after the stairs.
- The crossing manager's AI guard (5 Hz timer, separate from STAIRS) forces Exit AI if no
  crossing is running any more, the dog has gone 0.15 m past that limit, or AI lasts over 63 s.
  STAIRS stops sending speed the moment AI is being left.

Details:

- Turn it on with `robot.launch.py ... stairs_ai:=true` (or `stairs_ai: true` in
  `robot_params.yaml` when launching `obstacle_crossing.launch.py` without the argument).
  Speed `stairs_ai_speed` (0.12 m/s, hard cap 0.20).
- `ai_label_check` must pass first: a confirmed `stairs` track, planned as stairs, first step in
  the stairs range (13-18 cm), a top at least 19 cm, the live track still `stairs`, and the dog
  standing level. Otherwise it logs why and crosses the old way (`default_stairs`).
- Enter AI at the line-up spot (0.45 m before the first step, in the cell before). Walk slowly
  until the IMU pitch shows up, top, down and level again, then 0.5 m on, then Exit AI.
- Caps: no nose-up within 0.8 m = not stairs (Exit AI, abort); never more than 2.3 m or 60 s in
  AI (0.45 m + two 1.02 m cells), so it is out of AI by the cell after the stairs.
- Exit AI (then auto mode, then the manager switches back to the flat gait) runs on every way
  out: done, retry, abort, cancel, manual override, the caps, and crossing_manager shutdown
  (Ctrl-C / SIGTERM: the node keeps its ROS context alive long enough to send it).

### First try on the dog: `ai_gait_test`

On flat floor, at least 2 m clear, away from the stairs, remote in hand, our stack stopped (the
lab launch running):

```
ros2 run lite3_obstacle_crossing ai_gait_test                     # type AI to start
ros2 run lite3_obstacle_crossing ai_gait_test --ros-args -p speed:=0.05 -p seconds:=3.0
ros2 run lite3_obstacle_crossing ai_gait_test --ros-args -p exit_only:=true   # stuck in AI
```

It stands, enters AI, stands 3 s, walks `speed` (max 0.15 m/s) for `seconds` (max 4 s) on
`/nav_cmd_vel`, stands, exits AI, auto mode, flat_slow, and prints how far odometry moved. If
nothing happens on Enter AI, AI isn't unlocked yet. If it barely moves, cmd_vel doesn't drive
the AI gait, and `stairs_ai` must stay off until that is solved. Ctrl-C at any point sends
Exit AI.
