# lite3_gazebo_sim: Gazebo practice for the obstacle crossings

Runs the real obstacle-crossing code (`obstacle_detector`, `crossing_manager`, `mission_runner`) against a
Gazebo Fortress world with the stairs and the uneven terrain cells (named as in docs/NAMING.md), using **rendered** Livox Mid-360 and
Orbbec Gemini 335 point clouds instead of the raycast ones in `lite3_crossing_sim`. It also makes random
"challenge day" layouts and scores each run against ground truth that the robot never sees.

Laptop / group computer only. It is not needed on the robot.

## What is simulated, and what isn't

| Part | How |
|---|---|
| Stairs (15 cm step, 25 cm top, 15 cm down, 80 cm wide, handrail posts) and the triangles cell, `terrain_triangles` (10 cm rim 3 cm deep, 20 cm ledge on the right, 15° ramps on the left, 60 cm side walls) | Gazebo meshes built from the same numbers as the heightfield in `lite3_crossing_sim/world.py`. A test checks that the two agree. |
| Terrain cells | The lab's cells, `terrain_blocks` (8 × 8 blocks 9–19 cm, some slots empty, seeded) and `terrain_troughs` (four 17 cm troughs, 10 cm deep), and the booklet's `terrain_slats`, `terrain_pipe` and `terrain_diagonal`. Random arenas use the booklet cells; add `--terrain-kinds terrain_blocks terrain_troughs` for the lab ones. Models are named `<thing>_<index>`. |
| Gemini 335 | Gazebo depth camera: 90 × 65° FOV, 200 × 127 px, 0.26–6 m, 6 mm noise, 10 Hz, on the head at (0.30, 0, 0.12) m tilted 25° down. Published as `/camera/depth/points` in `camera_link`. |
| Mid-360 | Gazebo GPU LiDAR: 360° × (−7° to +52°), 1° grid (about 21k points), 1 cm noise, 10 Hz, at (0.12, 0, 0.15) m upright. Published as `/livox/points` in `livox_frame`. |
| The Lite3 itself | **Kinematic, not legged.** `gz_lite3` is `fake_lite3` (same `/cmd_vel`, `/simple_cmd`, gait limits, falls, leg-odometry error) moving the Gazebo model. Body height, roll and pitch follow the terrain under the feet. |
| Nav2 | `live_nav2`: the `fake_nav2` A* planner, but on a map built only from the Mid-360 + Gemini clouds (like a Nav2 costmap with obstacle layers on both). `nav:=ground_truth` uses the true map instead. `nav:=nav2` runs the real SLAM + Nav2 (`practice --nav nav2`). |
| Course walls | Optional `arena` in the scenario: 60 cm walls round the course. |

So it tests what the sensors actually see: detection, entry choice, classification, square-up, staging spot,
gait choice, the mission's search, and planning on sensor data. It does not test footholds or whether H-Step
can really climb 15 cm. That needs the robot.

## Run it

Build (with the rest of the workspace) on a machine with ROS 2 Humble and Gazebo Fortress (`ros-humble-ros-gz`,
included in `ros-humble-desktop-full`):

```bash
colcon build --packages-up-to lite3_gazebo_sim
source install/setup.bash
```

```bash
# the course layout, with the Gazebo window (WSL2 shows it through WSLg)
ros2 launch lite3_gazebo_sim gazebo_scenario.launch.py gui:=true

# a random challenge-day layout
ros2 run lite3_gazebo_sim random_layout --seed 7 --out /tmp/layout_7.yaml
ros2 launch lite3_gazebo_sim gazebo_scenario.launch.py scenario:=/tmp/layout_7.yaml gui:=true rviz:=true

# practise: generate N random layouts, run each, print a scored report
ros2 run lite3_gazebo_sim practice --count 5               # in Gazebo (about 2-3 min each)
ros2 run lite3_gazebo_sim practice --count 20 --headless   # fast heightfield sim, same scoring
ros2 run lite3_gazebo_sim practice --scenario my_layout.yaml
```

Launch options: `nav:=live|ground_truth|nav2` (`nav2` = the real slam_toolbox + Nav2 stack from `lite3_navigation`, mapping from scratch; needs Nav2 installed), `detector_clouds:=/camera/depth/points,/livox/points` (default: both), `mission:=false` (everything but the mission runner, so you can send
`CrossObstacle` goals or drive with teleop yourself), `detector_cloud:=/livox/points` (try the detector on the
LiDAR instead of the camera), `mission_delay:=8.0`, `rviz:=true` (RViz with `rviz/lite3_sim.rviz`).

In RViz (fixed frame `map`): `/camera/depth/points`, `/livox/points`, `/obstacles/markers`,
`/fake_nav2/costmap` (what the `nav:=live` planner thinks is blocked; `live_nav2` reuses the
`fake_nav2` node name). With `nav:=nav2`, tick the SLAM map, global costmap and plan displays instead.

Preview videos of a run (top-down map + Gazebo cameras, works headless): `tools/sim_preview/`.

### On the WSL2 laptop

The laptop setup script installs `ros-humble-desktop`, which has no Gazebo. Add it once and build
this package (it compiles a small Gazebo plugin):

```bash
sudo apt install ros-humble-ros-gz        # Gazebo Fortress + the ROS bridge
cd ~/lite3_ws && git pull
source /opt/ros/humble/setup.bash
colcon build --symlink-install --base-paths src .laptop_src --packages-up-to lite3_gazebo_sim
source install/setup.bash
export ROS_DOMAIN_ID=99 ROS_LOCALHOST_ONLY=1   # keep the sim's /cmd_vel away from the robot
ros2 launch lite3_gazebo_sim gazebo_scenario.launch.py gui:=true rviz:=true
```

WSLg opens both windows. If the Gazebo window stays black or crashes, try
`export LIBGL_ALWAYS_SOFTWARE=1` before the launch (slower, but it renders).

## Random layouts

`random_layout` puts the stairs and the box at random positions and headings inside a 10 × 8 m arena, picks a
random start pose, crossing order, leg-odometry error (0–5 %) and map→odom offset. A layout is only kept if
both faces of each obstacle have a clear 1.7 m approach corridor inside the arena, the obstacles are at least
1.2 m apart, the start is clear, and each next obstacle is within 4.2 m of where the dog will be. The mission
only says which *type* to cross next. Nothing says where anything is.

## Scoring (`practice`)

A run passes when:
- the mission completes, with the expected gait sequence, no fall, and no gait switch while walking,
- every obstacle got crossed, and the dog's **true** pose when it switched into the crossing gait was within
  10 cm sideways, 12 cm along and 6° of the true approach spot (true entry minus `cross_standoff` 0.45 m),
- every confirmed obstacle on `/obstacles` is a real one, of the right type (the far face of an obstacle after
  crossing it counts as the same obstacle).

## Tests

```bash
docker build -t lite3-gz-test -f test_support/Dockerfile.gazebo test_support
docker run --rm -v $PWD:/ws lite3-gz-test /ws/test_support/run_gazebo_tests.sh
# more layouts / other seeds:
docker run --rm -e LITE3_RANDOM_LAYOUTS=20 -e LITE3_GZ_LAYOUTS=5 -e LITE3_LAYOUT_SEED=7 -v $PWD:/ws lite3-gz-test /ws/test_support/run_gazebo_tests.sh
```

`test_layout.py` (seconds): layouts are valid and repeatable, the Gazebo meshes match the heightfield, and the
scoring rejects bad runs. `test_practice.py` (minutes): random layouts headless, then the course and random
layouts in Gazebo. Gazebo renders on the CPU in the container (`--headless-rendering`, Mesa), at about 6–10 Hz
per sensor. Run one sim at a time: on a 4-core machine, two sims at once starve Gazebo and runs fail for no real reason. On a slow machine, raise `mission_delay` so Gazebo has finished loading before the dog starts looking.

Results on 2026-11-01 (cloud, 4 CPUs): Gazebo, the course layout and random layouts 100–104 all pass, with approach spots within 5 cm and 2°. Headless, layouts 100–105 all pass. Before the side-on search fix, 3 of the 6 headless layouts failed.

## Things to check on the real robot

- Sensor mounts. `GEMINI_MOUNT` and `MID360_MOUNT` in `lite3_gazebo_sim/sdf_world.py` are guesses. Measure
  them on unit 07 and use the same numbers in the robot's TF.
- The Mid-360 can't see the stairs or the box rim close up: from about 0.45 m up, its −7° lower edge only
  reaches the floor about 3.7 m away. Near the dog, only the Gemini sees low edges. The real Nav2 costmap needs
  an obstacle layer on the Gemini cloud too.
- The real Mid-360 sees the dog's own body and the Gemini may see the front legs. Here the robot is invisible
  to its own sensors, so the real drivers need a self-filter (crop box) before the detector and the costmap.
