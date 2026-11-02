# lite3_navigation: online SLAM + Nav2 for the Lite3

The challenge bans a pre-built map, so the dog maps while it explores. This package starts:

| Node | What it does |
|---|---|
| `pointcloud_to_laserscan` (`lidar_to_scan`) | `/livox/lidar` → `/scan`, a 360° slice 0.2–0.9 m above the floor: walls and props, not the floor and not low obstacles |
| `slam_toolbox` (online async) | `/map` and TF `map → odom`, from the start of the run |
| Nav2 planner | Smac 2D on the global costmap (SLAM map + both clouds), unknown space allowed |
| Nav2 controller | MPPI with the **omni** model (the Lite3 strafes), flat_slow speeds: vx 0.4, vy 0.25, wz 0.8 |
| Costmaps | Voxel layers fed by **both** the Mid-360 and the Gemini 335. The Gemini covers low edges near the feet that the Mid-360 (−7° lower edge) can't see |
| `velocity_smoother` → `collision_monitor` → `/cmd_vel` | Stop zone 15 cm ahead of the nose, slow zone to 45 cm. Only on Nav2's output: the crossing manager publishes `/cmd_vel` directly |
| `bt_navigator` | `navigate_to_pose`, which `crossing_manager` and `mission_runner` already use |

Stairs, terrain cells and (for now) curtains are lethal in the costmaps on purpose. Nav2 only drives to the
spot in front of an obstacle; `crossing_manager` does the crossing.

## Run

On the group VC, after the robot drivers are up (odom → base_link TF, `/leg_odom2`, both clouds), and
**instead of** the course's `lite3_launcher` Nav2/SLAM (two `map → odom` publishers fight):

```bash
ros2 launch lite3_navigation navigation.launch.py odom_floor_z:=<see below>
ros2 launch lite3_obstacle_crossing obstacle_crossing.launch.py mission:=...
```

Options: `start_slam:=false` (Nav2 only), `start_nav2:=false` (SLAM only, e.g. to check the map while driving with the
remote), `lidar_topic:=...`, `params_file:=...`, `slam_params_file:=...`, `log_level:=warn`.

## Heights: two numbers to measure on unit 07

All heights in `config/nav2_params.yaml` are **metres above the floor**. The launch file shifts them into the
frames Nav2 uses (`lite3_navigation/params.py`):

- `base_height`: floor to `base_link` (body centre). About 0.30 in the sim. Measure it with the dog standing.
- `odom_floor_z`: z of the floor in `odom`. Run `ros2 run tf2_ros tf2_echo odom base_link` with the dog
  standing on flat ground: `odom_floor_z = z − base_height`. In the sim z = 0.30, so 0.0. If the robot's
  odometry keeps base_link at z = 0, it is −0.30.

Wrong values show up at once in RViz: the floor painted as obstacles all round the dog (too low), or the 10 cm
box rim missing from `/local_costmap/costmap` (too high).

## First robot session checklist

1. `ros2 topic list`: `/livox/lidar` is `sensor_msgs/PointCloud2` (Livox driver `xfer_format: 0`), and
   `/camera/depth/points` exists.
2. `ros2 launch lite3_navigation navigation.launch.py start_nav2:=false` and drive with the remote. In RViz
   (fixed frame `map`): `/scan` shows walls only, `/map` builds without smearing when turning on the spot.
3. Add Nav2 (`start_nav2:=true`, the default). Send 2D Goal Pose 2 m away. Watch `/local_costmap/costmap`: low obstacles from the
   Gemini, walls from the Mid-360, nothing on the dog itself.
4. Put a box in front and drive at it with a Nav2 goal behind it: the collision monitor must stop the dog
   (`/polygon_stop`).
5. Built-in auto-stop and obstacle avoidance on the dog must be off (0x21012109), or it may refuse later
   to push through curtains.

## Tests

`test/test_params.py` (no ROS): both sensors in both costmaps, voxel grid tall enough, MPPI omni within
the Lite3 limits, `/cmd_vel` chain, height shifting. The Gazebo practice runs the whole stack:

```bash
ros2 run lite3_gazebo_sim practice --count 3 --nav nav2
```

## SLAM pause during crossings

`crossing_manager` pauses SLAM (`/slam_toolbox/pause_new_measurements`, a toggle) from the square-up until
the dog is back on the flat gait. In Gazebo a `map → odom` correction in the middle of a square-up moved the
dog against the obstacle track and left it up to 13 cm off the approach spot, and scans taken while tilted
on the stairs smear the map. Odometry alone is good enough for the few metres of a crossing.

## Not done yet (next steps in the plan)

- Curtains: `cloud_gate` to remove confirmed curtain points before SLAM and the costmaps.
- Exploration planner (frontiers, gateways through obstacles, room look points).
