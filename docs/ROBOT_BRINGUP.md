# Robot bringup: the lab base layer with our SLAM and Nav2

One launch replaces `ros2 launch lite3_launcher lite3.launch.py slam:=True`:

```bash
ros2 launch lite3_navigation robot.launch.py                       # base layer + our SLAM/Nav2
ros2 launch lite3_navigation robot.launch.py crossing:=true        # + detector and crossing manager (dry run)
```

or from the laptop: `tools/deploy.sh --launch nav` and `tools/deploy.sh --robot --launch dry`.

**What runs on the real dog (24 Nov).** The defaults are now the settings that work there:
FAST-LIO on the body IMU (`fastlio_imu:=body`), the LiDAR over the NUC link once
(`lidar_once:=true`), no Nav2 through terrain cells (`terrain_gate:=false`), no depth snapshots,
and the colour camera subscribed only while a photo is taken. A mission from the laptop, wired:

```bash
LITE3_HOST=user@192.168.1.84 tools/deploy.sh --robot --launch mission:notes/box_test/box_one.yaml \
  --launch-args "floor_level:=false depth_snapshot:=false"
```

The NUC to VC link tops out around 92 Mbit/s; this stack uses about 35. Wait until
`ros2 topic hz /imu/data` is steady at 200 Hz before pressing g (the first 20-40 s after a
launch can dip). Don't launch with `scene:=true` yet: the scene spotter holds the raw depth
(~150 Mbit/s) and colour streams all run, which does not fit on the link.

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

**8. Record a bag** of steps 5 and 6, so it can be replayed (on the VC, LiDAR via the relay's copy):
`ros2 bag record /tf /tf_static /odom /obstacles /lite3_nav/relay/livox /imu/data /cmd_vel`.
Never add `/camera/depth/points` (440 Mbit/s) or the raw camera images: each is another full
copy over the NUC link and starves the IMU.

**9. Scene recognition (optional, 10 min).** docs/SCENE_ON_DOG.md, steps 1-3:
`ros2 launch lite3_obstacle_crossing scene.launch.py` beside the running stack (live spotter +
mock AI servers), hold a QR code, hazard sign and survivor picture in front of the camera, then
`ros2 run lite3_obstacle_crossing scene_check --report M02`. With the mission:
`robot.launch.py ... scene:=true mock_ai:=true`. Note the spotter's `CPU ...` line.
Network warning (24 Nov): the spotter subscribes to the raw depth image (~150 Mbit/s) and the
colour stream for the whole run, more than the link carries. Only try this with the dog
standing still and check `/imu/data` at 200 Hz while it runs; not for driving yet.

**Send back:** the lab-report output, the twist_mux dump, the preflight report
(`lite3_logs/check_*.md` on the VC), the measured `base_height`, and anything that surprised you.

**If it goes wrong:** stop with `tools/deploy.sh --stop`, then go back to the old way: the lab
launch in one terminal, and `tools/deploy.sh --launch dry` (crossing only) on top. That uses the
lab's Nav2 and SLAM again, with its tilting map.

## Network budget and the cloud relay (since 2026-11-20)

The Livox and Gemini drivers run on the NUC, behind the lab's domain bridge. Everything we run is
on the VC, and every VC process that subscribes to a NUC topic pulls its own copy over the one
1 Gbit link:

| Topic | Size | Rate | Per copy |
|---|---|---|---|
| `/camera/depth/points` | 3.8 MB | ~15 Hz | 55 MB/s (440 Mbit/s) |
| `/livox/points` | 0.44 MB | 10 Hz | 4.5 MB/s |
| `/livox/imu` | tiny | 200 Hz | tiny, but lost first when buffers overflow |

So `robot.launch.py` now starts **`cloud_relay`** (`relay:=true`, default): it alone subscribes to
the NUC clouds and republishes them on the VC as `/lite3_nav/relay/livox` (as received) and
`/lite3_nav/relay/camera` (every 4th row and column, within 3 m, 5 Hz: ~1/50 of the traffic). The
scan slice, costmaps, body_crop, terrain_gate, collision monitor and obstacle detector all read the
relay topics. Check: `ros2 topic info /livox/points` and `/camera/depth/points` should show
**1 subscriber** each (FAST-LIO reads `/livox/lidar`, a separate topic).

Launch arguments: `camera:=false` (default since 2026-11-20: no depth cloud at all until the relay
is proven on the dog), `camera_stride`, `camera_max_range`, `camera_rate`, `relay:=false` (old
behaviour), `dds_profile:=true` (Fast DDS with 4 MB socket buffers and 8 MB shared memory for every
process this launch starts, `config/fastdds_large_buffers.xml`; untested on the dog, so opt in and
watch the checks below).

`lidar_once:=true` (opt-in, 2026-11-24; needs `fastlio_imu:=body`, `relay:=true`): the LiDAR
crosses the NUC link once instead of twice. cloud_relay pulls only `/livox/lidar` (Livox CustomMsg),
republishes its bytes unchanged on `/lite3_nav/relay/livox_lidar` for our FAST-LIO, and decodes it
into `/lite3_nav/relay/livox` (x y z intensity) for our nodes; `/livox/points` is not subscribed.
Off = the old two-copy setup.

`snapshot_frames:=2` (default, 2026-11-24): each depth-snapshot pull unsubscribes after 2 frames
instead of pulling for the whole ~2 s stop (an image-mode pull left `/imu/data` with gaps up to
0.76 s and FAST-LIO diverged). `snapshot_frames:=0` restores the time-based pull.

`depth_snapshot:=true` (opt-in, 2026-11-22; needs `camera:=false`, `relay:=true`): the depth cloud
only during the mission's ~2 s cell stops. The mission publishes `/lite3_nav/depth_snapshot`
(Float32, seconds) at each stop; cloud_relay subscribes to `/camera/depth/points` for that long
(stride/range/rate as above) and unsubscribes again, and the detector types obstacles from those
2-3 still frames (2 snapshot votes on a track set its type alone, mainly to tell stairs from a
terrain cell). Costmaps stay LiDAR-only. Check on the dog: `ros2 topic info /camera/depth/points`
shows 0 subscribers while walking, 1 during a stop; the detector logs `depth snapshot N: k clouds`.

`depth_source:=image` (with `depth_snapshot:=true`, opt-in, 2026-11-22): if the 3.8 MB depth cloud
still drags the IMU/LiDAR rates down, the relay pulls `/camera/depth/image_raw` (0.6 MB, 16UC1 mm
or 32FC1 m) during the stop instead, reads the intrinsics once from the sibling `camera_info`, and
projects it on the VC into `/lite3_nav/relay/camera` (optical frame, same stride/range/rate). Check:
`ros2 topic info /camera/depth/image_raw` shows 1 subscriber only during a stop. Default
`depth_source:=points`.

## IMU gate (since 2026-11-21)

`robot.launch.py` starts nothing (not even the lab base / FAST-LIO) until `/livox/imu` has
arrived at >= 180 Hz with no gap over 0.05 s for 3 s in a row (`imu_gate`). FAST-LIO fixes gravity
and level from its first IMU samples; started during a dip (the IMU drops to 60-140 Hz while the dog
sits, and for up to a minute after it stands up) it settled a metre too low and every costmap
was useless. The gate logs the rate every 5 s while it waits, and starts anyway after 120 s with an
error. `imu_gate:=false` skips it.

## FAST-LIO on the body IMU (`fastlio_imu:=body`, since 2026-11-21)

The Livox IMU (`/livox/imu`) can reach the VC at 5-20 Hz and ~1.3 s late for long stretches
(seen all session on 2026-11-21, also with nothing of ours heavy running), while the dog's body IMU
(`/imu/data`) arrives at a steady 200 Hz over the same bridge. With `fastlio_imu:=body`,
`robot.launch.py` drops the lab's FAST-LIO and odom relay and starts:

- `imu_restamp`: `/imu/data` stamped on arrival (its own stamps count from the dog's boot) ->
  `/lite3_nav/imu_restamped`
- `fast_lio/fastlio_mapping` with `config/fastlio_body_imu.yaml` (the lab's mid360.yaml, IMU topic
  and extrinsic changed: the body IMU frame is base_link, LiDAR 0.187 m ahead, 0.125 m up,
  15 deg down)
- the lab's `odom_relay.py` with `lidar_frame: base_link` (FAST-LIO now reports base_link itself)

The IMU gate then watches `/imu/data`. Check `/livox/imu` vs `/imu/data` with `ros2 topic hz` to
decide which one to use.

### `floor_level:=true` (opt-in, 2026-11-22, untested on the dog)

On the dog, FAST-LIO's z sank 5-15 cm on each step off a ~20 cm box tile (course_1254: -0.07 m
before the pipe tile, -0.22 m after stepping back down to the same floor). Every height downstream
counts from the launch floor, so after a 20 cm sink Nav2 no longer sees a 20 cm box, and the SLAM
slice sits over the 55 cm walls. With `fastlio_imu:=body floor_level:=true` our `odom_level`
replaces the lab's `odom_relay.py`. It relays `/fastlio/odometry` to `/odom` and the TF in the same way,
but it measures the hall floor from the LiDAR (the lowest dense height band 0.6-2.5 m around the
dog, level scans only) and takes the drift off z. Watch `/lite3_nav/odom_z_drift`: it should stay
near 0 on the floor and come back to about 0 after a box. It should never follow the dog up onto a box.

## Pre-drive checks (2 min, every session)

Run these on the **VC**, not the laptop (a laptop subscriber is one more copy over the link).

1. Dog standing still on flat floor, remote in manual. Launch.
2. `timeout 12 ros2 topic hz /imu/data -w 400`: ~200 Hz, max gap under 0.05 s. FAST-LIO runs on
   this body IMU since 21 Nov (`/livox/imu` reached the VC at 5-20 Hz, ~1.3 s late).
3. Link load, 10 s: `a=$(awk '/eth1:/{print $2}' /proc/net/dev); sleep 10; b=$(awk '/eth1:/{print $2}' /proc/net/dev); echo $(( (b-a)*8/10/1000000 )) Mbit/s`
   About 35 with this stack; near 90 means something extra is pulling a big topic.
4. Odom stays put while the dog stands, for at least 2 minutes:
   `for i in $(seq 5); do date +%T; timeout 4 ros2 run tf2_ros tf2_echo odom base_link 2>/dev/null | grep -m1 Translation; sleep 30; done`
   Within a few cm. A drift of metres means FAST-LIO is losing IMU data: stop and fix that first.
5. `grep Udp: /proc/net/snmp` twice, 10 s apart: `RcvbufErrors` should not climb.
6. `ros2 topic info -v /camera/color/image_raw/compressed` and `/camera/depth/image_raw`: no
   subscribers between photos. `/livox/lidar`: 1 subscriber (the relay).

## Debugging FAST-LIO drift: what we know

- The lab stack alone (`ros2 launch lite3_launcher lite3.launch.py navigation:=False`) kept odom
  within 1 cm for 5 min (2026-11-20). Use it as the baseline: if that drifts too, the problem is the
  NUC/drivers, not us.
- Signs of IMU starvation, in the order they showed up: LiDAR and IMU arrive ~1 s late
  (`topic delay`), then the IMU rate falls, FAST-LIO prints `No Effective Points!`, `loc_guard`
  logs LOCALISATION JUMPs, the global costmap resizes every second, `/map` messages grow to tens
  of MB. Everything after the first two is a consequence, not a cause.
- A full power-cycle of the dog clears a backed-up IMU for a while; it is not a fix.
- CPU and memory are not the limit: 10 cores, ~13 % used and 0.6 of 6 GB with our stack.
- Even the lab stack alone showed `/livox/imu` at 10-15 Hz on the VC CLI while FAST-LIO stayed
  stable, so judge FAST-LIO by the odom check, and the IMU rate by comparing to the
  nothing-running baseline.
- **Confirmed fix (2026-11-20 evening):** with `cloud_relay` on and the camera off, the full
  stack ran with `/livox/imu` at ~197 Hz, `/livox/lidar` at 10 Hz, odom steady within 1-3 cm for
  5+ min, and two 1 m Nav2 goals SUCCEEDED (bags drive_1349, drive_1400): peak 0.36-0.39 m/s,
  heading within 1 deg, collision monitor passed every command unchanged (PR #16 self-filter works).
- Obstacle test (bag drive_1413): a bag dropped ~0.6 m ahead of the walking dog. The planner
  swerved, the collision monitor scaled every command to 60 % (`slowdown_ratio`) for ~3.5 s while
  the bag was in its slow-down zone, the dog replanned for ~10 s in the cramped space, walked round
  and the goal SUCCEEDED. No hard stop was needed.
- The NUC side can still drop out on its own (LiDAR silent, `/simple_cmd` unknown, switch LED for
  the NUC dark), seen twice that day after ~20 min. A power-cycle brings it back. Check
  `ros2 topic info /simple_cmd` (1 subscriber) before a drive, and note the time of any dropout.
- Switch modes with the VC aliases `lite3_auto` / `lite3_manual`. A bare
  `ros2 topic pub --once /simple_cmd ...` exits before it connects and the dog never gets it
  (add `-w 1` if you use it).
- Mode switches can arrive **late**: on 2026-11-20 a `lite3_manual` took effect 15-60 s after it
  was published (the lab bridge seems slow to forward a new, short-lived publisher). Never use it
  as a stop; the remote's manual switch is the stop. Wait for the dog to change mode before the
  next step. Nav2's velocity commands (a long-lived publisher) reached the dog within a fraction of
  a second.
- Record bags in a **VC** terminal. A bag recorded on the laptop caught only two topics. Open question for the lab/TA: how the domain bridge on the NUC is
  configured (QoS, buffers) and whether other groups see IMU loss.

## What not to do (real dog, 2026-11-20)

Learned the hard way in a 3-hour session where FAST-LIO kept drifting and Nav2 never drove.

- **Don't let several nodes subscribe to `/camera/depth/points`.** One copy is 3.8 MB per frame at
  ~15 Hz, about 55 MB/s (440 Mbit/s). The camera driver runs on the NUC, so every subscriber on
  the VC gets its own copy over the 1 Gbit link. Our two costmaps plus the collision monitor made
  ~1.3 Gbit/s: the link saturated, `/livox/imu` arrived seconds late at ~1 Hz, and FAST-LIO
  drifted while the dog stood still (hundreds of metres, then km). The lab stack alone (no camera
  subscribers) stayed within 1 cm for 5 min. Until the depth cloud is fetched once and shared
  downsampled, launch with `camera:=false`.
- **Don't record big clouds casually.** `/camera/depth/points` in a bag is another 440 Mbit/s copy;
  `/livox/points` is 4.5 MB/s. `/map` grew to 24-500 MB per message once odom drifted.
- **Don't start FAST-LIO with the dog sitting or moving.** Stand it still on flat floor first.
- **Don't drive before checking the inputs.** `ros2 topic delay /livox/imu` should be ~0.01 s
  (not seconds), and `timeout 4 ros2 run tf2_ros tf2_echo odom base_link` should stay within a few
  cm over a minute while the dog stands still.
- **Don't read a steady ~1 s LiDAR delay as a clock offset.** It was link lag; it vanished when
  nothing heavy was subscribed. (The VC can't set its clock anyway: it is a container.)
- **Don't trust a FAST-LIO that has run through rough handling** (e.g. a trough crossing): restart it.
- **Don't blame the laptop, switch or cables first.** The D-Link DGS-105GL in the NUC's path linked at
  1 Gbit on every port and was not the cause.
- **Don't expect git on the VC.** Code is copied by `tools/deploy.sh`; over the wired link use
  `LITE3_HOST=user@192.168.1.84 tools/deploy.sh`. Deploying overwrites whatever was there.
- **If Nav2 says "Aborting bringup"** (planner `get_state` timeout), just relaunch.
- **`base_height` is ~0.35 m**, not 0.30: launch with `base_height:=0.35 odom_floor_z:=-0.35`.
- CLI gotchas on the VC: `tf2_echo` never exits (wrap in `timeout`); `timeout ... ros2 topic delay | tail`
  prints nothing (output buffering).
