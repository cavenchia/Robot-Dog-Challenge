# Auto run: the dog explores, crosses and leaves on its own

How to start the competition mission (`config/mission_auto.yaml`) on the real dog. It runs on
top of [ROBOT_BRINGUP.md](ROBOT_BRINGUP.md): do that procedure (steps 0 to 6) once first. Until
then, nothing below has run on the dog. `robot.launch.py`, `explore`, `exit` and
`teleop_override` have only been run in Gazebo.

## What happens

1. `robot.launch.py` starts the lab base layer (drivers, FAST-LIO, twist_mux) without its own
   SLAM and Nav2. 5 s later it starts ours (slam_toolbox, Nav2), then the obstacle detector,
   crossing manager and `mission_runner`.
2. `mission_runner` waits until Nav2 is active. With `wait_for_start: true` it then waits in
   `WAITING_START` until you press **g** in the teleop. Nothing moves before that.
3. `auto_mode` sends `lite3_auto` (0x21010C03). From now on the dog obeys `/cmd_vel`.
4. `explore` drives to frontiers, crosses every obstacle it can (stairs, terrain cells,
   curtains), and goes up to things it can't classify yet. Before it ends, it looks squarely at
   walls with unexplored space behind them, because a curtain looks like a wall to SLAM. It ends
   when nothing is left inside `bounds`, or at `timeout`.
5. `exit` leaves through the open space it saw outside `bounds`.

`/mission/state` shows where it is: `WAITING_START`, `STEP:2/3:explore`, `EXPLORE:FRONTIER`,
`EXPLORE:CROSS:stairs`, `EXPLORE:LOOK_WALL`, `EXIT`, `COMPLETE` or `FAILED`.

## Before you go (laptop, 5 min)

1. `cd ~/lite3_ws && git pull`. Get on RI_network and book the dog. You need two people: one
   holds the remote, one runs the laptop.
2. Copy the mission: `mkdir -p missions && cp src/lite3_obstacle_crossing/config/mission_auto.yaml missions/auto.yaml`.

## At the dog

3. Power on and stand the dog up with the remote. Keep the remote in **manual**.
4. Measure the **bounds** and write them in `missions/auto.yaml`. Stand where the dog will start,
   facing into the arena. Then measure, in metres, `[behind, ahead, right, left]`, with behind
   and right negative. For example, start 0.5 m from the back wall, an 8 m deep and 8 m wide
   arena, centred: `[-0.5, 8.0, -4.0, 4.0]`. The exit is any open space found **outside** these
   bounds, so they must follow the walls. Leave out a few cm of slack.
5. Put the dog at the start, facing into the arena, **on level floor**. FAST-LIO keeps the tilt
   it starts with.
6. Stop any `lite3.launch.py` that is running on the VC. Our launch starts the base layer
   itself.

## Start

7. Launch everything:
   ```bash
   tools/deploy.sh --robot --launch mission:missions/auto.yaml
   ```
   Add the same `--launch-args` you found in ROBOT_BRINGUP (`lab_drop`, `cmd_vel_out`,
   `base_height`).
8. Open the teleop in a second terminal, on the VC:
   ```bash
   ssh user@192.168.10.84
   export ROS_DOMAIN_ID=14; source ~/ros2_ws/install/setup.bash
   ros2 run lite3_obstacle_crossing teleop_override
   ```
   If you changed `cmd_vel_out`, add `--ros-args -p cmd_vel_topic:=<same topic>`.
9. Check it's ready before you press g:
   - The teleop status line shows `mission: WAITING_START`.
   - `tools/deploy.sh --check --no-copy --no-build` passes `map -> odom level` and shows one
     `slam_toolbox` and one `bt_navigator`.
   - RViz on the laptop (fixed frame `map`) shows `/map` round the start.
10. Remote person ready? Press **g**. The dog switches to auto mode and starts exploring.

## While it runs

| You want to | Do |
|---|---|
| Stop it now and keep the run going | **space** in the teleop: the mission pauses, Nav2 is cancelled, you can drive with w/a/s/d/q/e. **r** hands back and retries the step, **n** skips it |
| Answer a step that failed (state `WAITING_OPERATOR:...`) | **r** retry, **n** skip, **k** abort |
| Hard stop | switch the **remote to manual**. This always works, even if ROS is down |
| End everything | `tools/deploy.sh --stop`, then `lite3_manual` on the VC |

Watch the log with `tools/deploy.sh --attach` (Ctrl-b then d to detach).

## Untested on the dog (check these first)

- `robot.launch.py`: the lab filter, twist_mux routing, and `base_flat` (ROBOT_BRINGUP steps 1–4).
- Nav2 driving the real dog (ROBOT_BRINGUP step 6).
- `explore` and `exit`: frontier goals and curtain looks have only run in Gazebo, where the legs
  are not simulated.
- `teleop_override`: try **space**, a drive key and **r** once while the dog stands still,
  before the first auto run.
- Curtain crossing: the push-through has not run on a real curtain.

After a run, record what happened: `ros2 bag record /tf /tf_static /map /scan /mission/state
/obstacles /cmd_vel`, and note the bounds you used.
