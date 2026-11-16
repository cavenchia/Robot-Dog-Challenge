# Robot bringup: the lab base layer with our SLAM and Nav2

One launch replaces `ros2 launch lite3_launcher lite3.launch.py slam:=True`:

```bash
ros2 launch lite3_navigation robot.launch.py                       # base layer + our SLAM/Nav2
ros2 launch lite3_navigation robot.launch.py crossing:=true        # + detector and crossing manager (dry run)
```

or from the laptop: `tools/deploy.sh --launch nav` and `tools/deploy.sh --robot --launch dry`.

## What it does

1. **Lab base layer.** It runs the lab's own `lite3.launch.py` with the same arguments
   (`lab_args`, default `slam:=True`), so the drivers, FAST-LIO, `twist_mux` and whatever
   else the lab file starts come up exactly as before. On the way it drops everything that
   belongs to the lab's SLAM and Nav2: nodes from `nav2_*`, `slam_toolbox`,
   `pointcloud_to_laserscan`, amcl and map server packages, `nav2_bringup` includes and Nav2
   component containers (rules in `src/lite3_navigation/lite3_navigation/lab_filter.py`).
   Every decision is printed as `lab: keep ...` or `lab: DROP ...`.
2. **Ours, 5 s later** (`nav_delay`): `flat_base`, the Mid-360 scan slice, `slam_toolbox` and
   Nav2 from `lite3_navigation`, and with `crossing:=true` the obstacle detector and crossing
   manager (and `mission_runner` with `mission:=...`).

We don't have the lab file itself yet, so the filter works by package names. Check what it does
with the report tool (step 1 below) before the dog moves.

### Two fixes that come with it

- **A level map frame.** slam_toolbox takes its flat 2D pose and pushes it through the full 3D
  `odom -> base_link` transform, so the body's pitch, roll and height at each scan end up in
  `map -> odom`. That is the jump we saw in the lab map frame (17° pitch in cells1, 22 to 32 cm
  in z on stairs1), and our own slam_toolbox would have done the same. Ours now tracks
  `base_flat`: base_link's x, y and yaw on odom's z = 0 plane, published by `flat_base` for every
  `odom -> base_link`. The scan slice is cut in `base_flat` too, so it stays level when the body
  pitches.
- **Our Nav2's internal velocity topics moved under `/lite3_nav/`** (controller output
  `/lite3_nav/cmd_vel_raw`, smoother output `/lite3_nav/cmd_vel_smoothed`). If the lab
  `twist_mux` listens on a common name like `/cmd_vel_nav`, it could otherwise pass the raw
  controller output to the dog, skipping the smoother and the collision monitor.

## Launch arguments

| Argument | Default | Use |
|---|---|---|
| `lab_launch` | `lite3_launcher/lite3.launch.py` | `pkg/file` or a path. `none` if the base layer is started some other way |
| `lab_args` | `slam:=True` | arguments for the lab file, e.g. `"slam:=True foo:=bar"` |
| `lab_drop` / `lab_keep` | | extra regexes (package, executable or node name) to drop or to keep |
| `nav_delay` | `5.0` | seconds before our SLAM/Nav2 start |
| `odom_floor_z` | `-0.30` | z of the floor in odom. FAST-LIO starts base_link at z = 0 (stairs1 and samplelayout_inside2 bags: -0.02 and -0.00), so this is minus `base_height` |
| `base_height` | `0.30` | floor to body centre, standing. Measure it |
| `cmd_vel_out` | `/cmd_vel` | the topic Nav2's last stage and the crossing code drive on (see step 4) |
| `crossing`, `dry_run`, `mission` | `false`, `true`, `''` | the obstacle-crossing nodes |

## Test procedure for the next dog session

Two people: one holds the remote (manual mode is the emergency stop), one runs the laptop.
Bring the laptop on RI_network. Steps 0 and 1 need no dog.

**0. Get the lab file (2 min).** `tools/deploy.sh --fetch-lab` copies `lite3_launcher`
(launch and config files, no maps) into `notes/lab_launcher/`. Commit it on a branch, so we can
read what it starts and set the filter rules by name instead of by guess. If it says
`lite3_launcher not found`, the lab launch runs on another computer: tell caven, and use
`lab_launch:=none` for now.

**1. Keep/drop report (2 min).** `tools/deploy.sh` (copy and build), then
`tools/deploy.sh --lab-report`.
- Expect **keep** for the drivers (Livox, Orbbec), FAST-LIO, `twist_mux`, bridges and
  robot_state_publisher.
- Expect **DROP** for slam_toolbox, Nav2 (or `nav2_bringup`), pointcloud_to_laserscan,
  amcl and map_server.
- Exit code 1 and a "CHECK these kept entries" list means something that looks like SLAM/Nav2
  survived. Add it with `--launch-args "lab_drop:=<package>"`, re-run the report, and pass the same
  `--launch-args` when you launch.
- A line `event handler NOT FILTERED` means the lab file starts part of its Nav2 from an event.
  Save the output and send it to caven before going on.

**2. Start (dog standing on flat floor, 3 min).** Start FAST-LIO only on flat floor. Stop any
running `lite3.launch.py` first. Then run `tools/deploy.sh --launch nav` and
`tools/deploy.sh --attach` to watch it. Expect the `lab:` lines, then after 5 s
`flat_base`, `slam_toolbox` and the Nav2 lifecycle manager reporting "Managed nodes are active".

**3. Preflight (2 min).** `tools/deploy.sh --check --no-copy --no-build`. New checks:
- `map -> odom level` should PASS: tilt under 1° and z under 3 cm. A FAIL means a second
  `map -> odom` publisher (`ros2 run tf2_ros tf2_monitor map odom` names it) or no `flat_base`.
- There should be no FAIL for `node slam_toolbox` or `node bt_navigator`. More than one of
  either means the lab's copy is still running.
- `odom -> base_link` prints `odom_floor_z = z - base_height`. Tape-measure `base_height`
  (floor to body centre, standing). If it isn't 0.30, relaunch with
  `--launch-args "base_height:=0.32 odom_floor_z:=-0.32"`.

**4. twist_mux (5 min).** We don't know its inputs yet.
```bash
ros2 param dump /twist_mux          # inputs: topic, priority, timeout; and the output topic
ros2 topic info -v /cmd_vel         # who subscribes (the bridge) and who publishes
ros2 topic hz /cmd_vel              # with nothing driving: must be silent
```
Save the dump in `notes/lab_launcher/`. Then pick one:
- `twist_mux` outputs on `/cmd_vel` and has a joystick or teleop input with higher priority:
  route ours through it, so the joystick can always take over. Use
  `--launch-args "cmd_vel_out:=<its navigation input topic>"`. Check with
  `ros2 topic info /cmd_vel -v` that `collision_monitor` and `crossing_manager` no longer
  publish there.
- Otherwise keep `cmd_vel_out:=/cmd_vel`. This is what worked on 3 Nov.

Either way, our own `teleop_override` (space bar) still stops the dog.

**5. SLAM only, driving with the remote (10 min).** In RViz on the laptop (fixed frame `map`),
show `/map`, `/scan`, TF and `/livox/points`. Drive two slow laps of the arena.
- `/scan` shows the walls, not the floor.
- `/map` builds without smearing when the dog turns on the spot.
- `ros2 run tf2_ros tf2_echo map odom` keeps z at 0.00 and roll and pitch at 0, also while
  the dog stands on the 10 cm course base or on a terrain cell. (Before this change the lab map
  tilted there.)

**6. Nav2 (10 min).** Send a 2D Goal Pose 1.5 m away on open floor, with the remote ready.
- `/local_costmap/costmap` shows walls and low edges, and nothing on the dog itself.
- The dog drives there smoothly. A box placed in its path slows and stops it (collision
  monitor).
- If it doesn't move, check `ros2 topic echo /cmd_vel` against the twist_mux decision in step 4.

**7. Crossing (as before).** Relaunch with `tools/deploy.sh --robot --launch dry`, check
`/obstacles` and the markers in front of each obstacle, then do one crossing with a spotter
(main README, "First session on the robot", steps 2 and 4).

**8. Record a bag** of steps 5 and 6, so it can be replayed:
`ros2 bag record /tf /tf_static /map /scan /livox/points /imu/data /cmd_vel /local_costmap/costmap /camera/depth/points`.

**9. Scene recognition (optional, 10 min).** docs/SCENE_ON_DOG.md, steps 1-3:
`ros2 launch lite3_obstacle_crossing scene.launch.py` beside the running stack (live spotter +
mock AI servers), hold a QR code, hazard sign and survivor picture in front of the camera, then
`ros2 run lite3_obstacle_crossing scene_check --report M02`. With the mission:
`robot.launch.py ... scene:=true mock_ai:=true`. Note the spotter's `CPU ...` line.

**Send back:** the lab-report output, the twist_mux dump, the preflight report
(`lite3_logs/check_*.md` on the VC), the measured `base_height`, and anything that surprised you.

**If it goes wrong:** stop with `tools/deploy.sh --stop`, then go back to the old way: the lab
launch in one terminal, and `tools/deploy.sh --launch dry` (crossing only) on top. That uses the
lab's Nav2 and SLAM again, with its tilting map.
