# Lite3 obstacle crossing (ROS 2 Humble)

Code for the robot dog challenge: the Lite3 finds the stairs and the uneven-terrain cells by itself, drives to a spot squarely in front of the entry, stops, switches gait, crosses slowly in a straight line, switches back, and carries on with Nav2. Nothing is marked by hand on the map.

New to the team? Start with [docs/GETTING_STARTED.md](docs/GETTING_STARTED.md): access, laptop setup, tests, the GitHub workflow and robot safety.
Names for the cells, scenes, Gazebo models and rosbags: [docs/NAMING.md](docs/NAMING.md).
On the robot, start everything with `ros2 launch lite3_navigation robot.launch.py`: see [docs/ROBOT_BRINGUP.md](docs/ROBOT_BRINGUP.md). For a full autonomous run (explore, cross, exit), see [docs/AUTO_RUN.md](docs/AUTO_RUN.md).
Mission behaviour caven has confirmed (check code reviews against it): [docs/CONFIRMED_RULES.md](docs/CONFIRMED_RULES.md).

Status (2026-11-24): runs on the real dog. One-tile box missions pass on the flat platform and the troughs; the triangles are being tuned. Real-dog settings, the network budget and pre-drive checks are in [docs/ROBOT_BRINGUP.md](docs/ROBOT_BRINGUP.md). The "First session on the robot" steps below are from before the first run and partly outdated.

## Packages

| Package | What it is | Goes on the group computer? |
|---|---|---|
| `src/lite3_obstacle_msgs` | `Obstacle`, `ObstacleArray`, `ObstacleHint` messages and the `CrossObstacle` action | yes |
| `src/lite3_obstacle_crossing` | the nodes: `obstacle_detector`, `crossing_manager`, `mission_runner`, `gait_check` | yes |
| `src/lite3_navigation` | online SLAM (slam_toolbox on a Mid-360 slice, no pre-built map) and Nav2: costmaps from both clouds, MPPI omni, Smac 2D, collision monitor (see its README) | yes (`robot.launch.py` runs the lab's lite3.launch.py without its Nav2/SLAM, then ours) |
| `src/lite3_crossing_sim` | headless test sim: fake Lite3 (gait limits, falls), fake Nav2 (A* planner), depth camera raycast | optional |
| `src/lite3_gazebo_sim` | Gazebo Fortress practice: stairs, terrain cells (triangles, blocks, troughs, booklet cells) and curtains, rendered Mid-360 and Gemini 335 clouds, planner on live clouds, random challenge-day layouts scored against ground truth (see its README) | no (laptop) |
| `test_support/` | Dockerfile and scripts for the cloud tests, a stand-in `nav2_msgs`, and a copy of DEEP's `transfer_interfaces` | **no** (the robot has the real ones) |

## How it works

```
 depth cloud ──▶ obstacle_detector ──/obstacles──▶ crossing_manager ──/cmd_vel, /simple_cmd──▶ Lite3
 (Gemini 335,    floor fit, raised-point          (CrossObstacle action)
  + Mid-360)
                 clusters, face + entry,               ▲      │ NavigateToPose
                 type from obstacles.yaml,             │      ▼
                 tracks in map frame           mission_runner   Nav2
```

1. **obstacle_detector** takes the depth point cloud (and the Mid-360 as a second, position-only source: see below), transforms it into `map`, finds the floor height, keeps points 4 cm to 1.5 m above it, and clusters them. For each cluster it fits a rectangle and, for each side facing the camera, measures the edge height along that side. The **entry** is the lowest stretch of edge that is at least 50 cm wide (the dog is 37 cm) and no higher than 16 cm. On the box, that picks the ~10 cm front-left ramp over the 20 cm ledge on its own. Each obstacle is classified by its first step height, face width and depth using `config/obstacles.yaml`, and tracked over time. RViz markers are on `/obstacles/markers` (orange = seen, green = confirmed, blue = crossed).
   Every 5 cm cell of the cloud is sorted into **low** (top at most 40 cm: steps, slats, pipes), **tall** (walls, posts) or **hanging** (nothing below 25 cm, and floor seen beyond it along the line of sight, within 1.5 m: a curtain's cloth. The camera can't see the floor under the cloth itself, so the floor is looked for behind it). Low cells make the step and terrain candidates as above. Hanging cells make a **curtain** candidate when they form a thin panel (at most 20 cm thick, at least 50 cm wide) with posts or wall ends at both sides, and the clear height under it is measured. A hanging thing that matches no type is classified `blocked` and never crossed. A **terrain cell** (slats, pipes or diagonal slats between two side walls, steps under 12 cm) is told from the triangles cell (`terrain_triangles`) by the height of its inside (under 19 cm). The confirmed obstacles (and the ones already crossed) are also published as points on `/obstacles/footprints` (map frame, for the global costmap) and `/obstacles/footprints_local` (odom frame, for the local one), which Nav2's `known_layer` keeps: the LiDAR wipes low obstacles behind the dog, and in Gazebo Nav2 then walked the dog back onto the stairs or terrain cell it had just crossed.
   With `cloud_topics: [camera, lidar]` each cloud is detected separately. The camera (first) alone sets the type and the exact entry. The Mid-360 adds candidates all round and further away, outside the camera's view, with no type: the mission then drives up to look with the camera. Merging both clouds into one cluster was tried and made the entry jump by ~10 cm in Gazebo, so it isn't done.
2. **crossing_manager** runs one crossing as a `CrossObstacle` action:
   - `NAV_TO_PRESTAGE`: Nav2 goal 1.1 m in front of the entry, facing it. If Nav2 refuses, it backs off 0.3 m and retries.
   - `SQUARE_UP`: holonomic P control on the live detection until it is within 3 cm sideways, 5 cm in distance and 2.5° of square. This is done from 1.1 m because the camera can't see the step edge with the nose right at it.
   - `APPROACH`: straight forward on odometry to 0.45 m (nose about 15 cm from the edge). Every crossing starts from the same pose relative to the obstacle.
   - `SETTLE` 1 s, `SWITCH_GAIT` (for example H-Step for the stairs), wait 1.5 s.
   - `CROSS`: straight on odometry at 0.10–0.12 m/s with heading hold, far enough that the back legs are clear. It aborts on more than 35° of tilt or on timeout.
   - `SETTLE`, switch back to the flat gait, mark the obstacle crossed.
   - SLAM (`slam_toolbox`) is paused from the gait switch until the dog is back on the floor in the flat gait: tilted LiDAR scans would draw false walls.
   Failures early in a crossing are retried on their own (see "Failure recovery" below). A failure further onto the obstacle stops the dog in its current gait, because switching gait or backing down a flight of stairs on its own is riskier than standing still.
3. **mission_runner** runs a list of steps (`goto`, `cross: {type: ...}`, `wait`, `gait`, `auto_mode`). To find an obstacle it turns on the spot in 40° steps, stopping 2 s at each to look. If something was seen but was too far away to classify, it drives up to it for a closer look. If it still hasn't found it, it walks round anything raised that showed no entry (`/obstacles/unexplored`, for example the triangles cell seen side-on, which is just a 60 cm wall) and looks from the other sides. Random layouts in the sim showed the dog failing half the time without this.
   Two more steps explore an unknown arena (booklet layout, no pre-built map):
   - `explore: {bounds: [xmin, xmax, ymin, ymax], timeout: 900}`: bounds are the arena outline in the frame of the dog's start pose (x ahead, y left), measured on the day. The mission keeps picking the cheapest of three kinds of target, ranked by Nav2's real plan length: a **frontier** (edge of the known map inside the bounds), a **gateway** (a confirmed obstacle it can cross, which opens the space behind it: crossed with the normal `CrossObstacle` action) and an **inspect** target (something seen too far away to classify). A curtain that doesn't give way is marked blocked; so is a gateway that fails twice. It ends when nothing is left inside the bounds.
   If no target is left but some frontiers had no plan, it first drives to a spot 1.3–2.4 m from the nearest one and looks at it (a curtain behind a corner is often seen only from there), then tries those frontiers again.
   Before it ends, it also faces every stretch of wall inside the bounds that has unknown space right behind it and that the camera never looked at squarely (from about 1.5 m, at most `wall_look_max` = 10 of them). A curtain is a wall to SLAM, so it closes its doorway on the map and leaves no frontier; if the dog only walked past it side-on, the detector never labelled it (Gazebo walled arena 3).
   - `exit: {timeout: 120}`: leaves through the open space seen outside the bounds. Only a way out whose plan passes through floor the dog has actually seen in a gap counts (a map leak over a wall while the dog was tilted was once taken for the exit).
4. **teleop_override** is a keyboard manual override for a running mission (see below).

## Failure recovery and manual override

The aim is that one failed crossing never ends the run.

| What goes wrong | What happens |
|---|---|
| Nav2 rejects, aborts or doesn't finish in `nav_timeout` (120 s) on the way to an obstacle | Cancels it and tries again with the pre-stage pose 0.3 m further back, 3 tries in all. Then the whole attempt is retried. |
| Square-up can't settle in 25 s (obstacle lost from view) | The whole attempt is retried. |
| The dog stops making progress (2 cm in `stall_time`, 8 s) or times out while driving in or crossing | If it is no more than `backout_max_dist` (0.35 m, front legs on the first step) onto the obstacle, it **backs out** straight along its own line in the same gait, switches to the flat gait and tries again from Nav2. Up to `cross_attempts` (3) attempts per obstacle. |
| Stall further on than 0.35 m, or tilt over 35° | Stops, stays in its gait, and the mission waits for the operator. It never retries on its own from part-way up. |
| A mission `goto` fails or takes longer than `goto_timeout` | Retried `goto_retries` (2) times. |
| A `cross` step fails (not found, or the crossing manager gave up) | Search and cross again `cross_retries` (1) time, then `on_fail`. |
| A step still fails after its retries | `on_fail: operator` (default): the dog stands still and the mission waits for r / n / k from the teleop. `skip` goes on to the next step, `stop` ends the mission. Set it for the whole mission at the top of the mission file, or per step. |

Every step also listens to the operator: any key in the teleop takes control at once.

**Manual override.** Run this in its own terminal (laptop or group computer, same `ROS_DOMAIN_ID`) for the whole run:

```bash
ros2 run lite3_obstacle_crossing teleop_override
```

| Key | |
|---|---|
| g | go: start a mission that waits for it (`wait_for_start: true`, as in `config/mission_auto.yaml`) |
| space | take over and stop. The mission and crossing manager stop sending `/cmd_vel` at once, cancel Nav2 and pause |
| w s / a d / q e | forward-back / strafe / turn (any of them also takes over). The dog stops 0.6 s after you let go |
| x, + / - | stop, faster / slower |
| 1 2 3 | gait flat_slow / rug_general / rug_h_step (it stops for 1 s first) |
| m | hand driving to the Lite3 remote (lite3_manual), for example to walk it up the stairs by hand |
| r | hand back: retry the step the mission was on |
| n | hand back: skip that step (for example after you drove it over the obstacle) |
| k | abort the mission |

How it works: the teleop publishes a latched `/manual_override` (Bool). While it is True nothing autonomous publishes `/cmd_vel`, and it stays True even if the teleop is closed, so the dog never drives off by itself. `r` / `n` / `k` go on `/mission/command`, and the mission reports what it is doing on `/mission/state`. Without the teleop you can answer a waiting mission with `ros2 topic pub --once /mission/command std_msgs/String "{data: retry}"`.

Before you press r, leave the dog standing on flat ground, square to nothing in particular: the crossing starts again from Nav2, and it switches to the flat gait first if you left it in a crossing gait.

**The Lite3's own remote is still the emergency stop.** The teleop goes through `/cmd_vel`, so it only works while the robot is in auto mode and the ROS stack is up.

## Run the tests (cloud or any Linux machine with Docker)

```bash
docker build -t lite3-humble-test test_support
docker run --rm -v $PWD:/ws lite3-humble-test /ws/test_support/run_tests.sh
```

This runs 10 geometry unit tests, 3 override unit tests and 6 end-to-end runs: the course layout, a shuffled "challenge day" layout (start facing away from both obstacles, 5% leg-odometry error, different map→odom offset), the gait-check tool, and three failure runs:

- `scenario_nav_failures`: Nav2 aborts the mission's first goal, hangs on its retry (time-out and cancel), and aborts the first goal to the stairs. The mission still completes.
- `scenario_stall`: the first stairs crossing stalls 0.3 m in. The dog backs out in H-Step, goes to the flat gait, and crosses on the second attempt.
- `scenario_override`: a scripted operator (using the same code as the teleop) takes over while the dog squares up to the stairs and backs it up, takes over again while Nav2 drives to the box and turns it, then answers "skip" when the mission waits on an impossible step. It checks that nothing autonomous sent `/cmd_vel` while the operator had control.

The sim makes the dog "fall" if it meets an edge or slope beyond the current gait's limit, so passing means it squared up, picked the right entry and gait, and cleared each obstacle completely. Running several test containers at once? Give each its own `-e ROS_DOMAIN_ID=<n>`, or they hear each other.

Walled arenas like the booklet's Figure 1 (random cells, doorways, a curtain, a terrain cell, the stairs and an exit; the dog explores with no map and leaves by the exit): `ros2 run lite3_gazebo_sim random_arena --seed 3 --out /tmp/arena_3.yaml`, run them with `ros2 run lite3_gazebo_sim practice --arenas 2 --nav nav2`, or in Docker with `-e LITE3_K=arena -e LITE3_GZ_ARENAS=1 -e LITE3_ARENA_SEED=<n>` on `run_nav2_tests.sh`. The score checks that every obstacle on the route was found, typed right and crossed in the right gait, that the dog left by the real exit, and counts false detections.

Gazebo with the **real** SLAM + Nav2 stack (`lite3_navigation`): `bash test_support/run_nav2_tests.sh` in an image with Gazebo Fortress, Nav2, slam_toolbox and pointcloud_to_laserscan (on a laptop: `apt install ros-humble-navigation2 ros-humble-slam-toolbox ros-humble-pointcloud-to-laserscan`, then `ros2 run lite3_gazebo_sim practice --count 3 --nav nav2`).

## Install on the group computer (Group 14, 192.168.10.84, ROS_DOMAIN_ID 14)

```bash
# copy src/lite3_obstacle_msgs and src/lite3_obstacle_crossing (and the sim, if you like) into ~/ros2_ws/src
cd ~/ros2_ws
ros2 interface show transfer_interfaces/msg/MotionSimpleCMD   # must exist (the lab stack has it)
ros2 interface show nav2_msgs/action/NavigateToPose           # must exist (Nav2)
colcon build --symlink-install --packages-select lite3_obstacle_msgs lite3_obstacle_crossing lite3_navigation
source install/setup.bash
```

If `transfer_interfaces` is missing on the VC, copy `test_support/transfer_interfaces` (it's DEEP's own package) into `src` too. Never build `test_support/nav2_msgs` there.

## First session on the robot (in this order)

1. **Names.** Run `ros2 topic list` and `ros2 run tf2_tools view_frames`. Check the depth cloud topic (default `/camera/depth/points`; the Orbbec driver needs `enable_point_cloud:=true`), and the `map`, `odom` and `base_link` frames. Fix them in `config/robot_params.yaml`.
2. **Detector only.** With Nav2 up, run `ros2 launch lite3_obstacle_crossing obstacle_crossing.launch.py dry_run:=true`. Point the dog at each obstacle from 1–2 m and watch `/obstacles/markers` in RViz, and `ros2 topic echo /obstacles`. Check the entry arrow sits on the stairs centre and on the box's front-left ramp, and that `entry_step_height` reads about 0.15 and 0.10.
3. **Gait codes**, one at a time, in open space, with a hand on the remote, after `lite3_auto`:
   `ros2 run lite3_obstacle_crossing gait_check --ros-args -p gait:=rug_h_step` (then `rug_general`, `flat_slow`). These codes are community-documented and untested on the course robots.
4. **One crossing** with a spotter:
   `ros2 action send_goal /cross_obstacle lite3_obstacle_msgs/action/CrossObstacle "{obstacle_type: stairs}" --feedback`.
   Cancel with Ctrl-C, which stops the dog.
5. **Override drill** (before the first full mission): start a mission, press space mid-crossing approach, drive a little, press r, and check it carries on. Then try `m` to hand over to the remote and back.
6. **Full mission:** `ros2 launch lite3_obstacle_crossing obstacle_crossing.launch.py mission:=<your mission.yaml>` (example in `config/mission_example.yaml`).

## Things to measure and tune

- `config/obstacles.yaml`: the type ranges (step height, face width, depth) and `min_depth`, the real front-to-back length, used for how far to drive. Re-measure the real stairs and box.
- `nav_standoff` (1.1 m) and `cross_standoff` (0.45 m) in `robot_params.yaml`: where the dog stops before the edge.
- Crossing speeds (0.10 m/s stairs, 0.12 m/s box) and `max_tilt_deg`.
- Detector: `max_entry_step` (0.16), `min_entry_width` (0.50), `max_range` (4.5 m), `classify_range` (3.5 m).

## Known limits and assumptions

- The sim is kinematic. It checks geometry, gait choice and the sequence, not real footholds. Real stair-climbing in H-Step at 15 cm is right at the gait's limit.
- Leg odometry on stairs may under-read. The crossing is odometry-driven with a timeout, so watch the first real runs.
- The 15 cm stair step is exactly the H-Step limit. If H-Step can't do it, stairs may need the AI gait, if the course robots have it activated.
- `/cmd_vel` is published best-effort (that is what DEEP's `transfer` node subscribes with). If `lite3_launcher` puts a velocity smoother or mux in between, set `cmd_vel_topic` and `cmd_vel_best_effort` to match.
- The teleop's `m` key relies on the community-documented lite3_manual / lite3_auto codes, like the gaits. Check them in the first session. Leg odometry decides how far to back out, so a back-out on real stairs is only as good as the odometry.
- Curtains are found from geometry only (a hanging panel with clear floor under it between two posts). The camera vote that should confirm "cloth" is not written yet. The curtain bottom height (25–90 cm allowed) and the terrain cell heights in `obstacles.yaml` are guesses from the booklet pictures: measure them in practice week.
- `ObstacleHint` (camera/YOLO labels) is supported by the detector, but no YOLO node publishes it yet. Geometry alone classifies the two obstacles in the sim.

## References

- [DeepRoboticsLab on GitHub](https://github.com/DeepRoboticsLab): DEEP Robotics' official repos for the Lite3.
  - [deep_robotics_model](https://github.com/DeepRoboticsLab/deep_robotics_model): official Lite3 URDF and meshes.
  - [Lite3_ROS](https://github.com/DeepRoboticsLab/Lite3_ROS): DEEP's ROS packages for the Lite3.
  - [fast-livo2-deep-robotics](https://github.com/DeepRoboticsLab/fast-livo2-deep-robotics): FAST-LIVO2 on the Lite3. Its README powers a Livox Mid-360 from the dog's 24 V XT30 port and links 3D-printable mounts for the top-cover holes.
