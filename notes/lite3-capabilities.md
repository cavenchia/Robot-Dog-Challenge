# DEEP Robotics Lite3: capabilities and documentation

> **Update 2026-11-02:** the official Motion Host Communication Interface V1.1.0-0 (DingTalk guide, screenshots in notes/lite3-official-docs/) confirms every gait/mode code below that is marked "community". Gaits only switch in move mode (0x21010D06) and not in AI state; AI state can't use navigation mode. Full details: notes/lite3-official-docs/lite3-docs-summary.md.

Compiled 2026-10-29 for the SUTD Intelligent Robotics robot dog challenge. Read alongside [lab-exercises-summary.md](lab-exercises-summary.md), which has the course-specific setup (IPs on `RI_network`, `lite3_launcher`, `lite3_auto`/`lite3_manual` aliases). Where the course setup and the factory defaults below differ, **the course setup wins**: the lab robots have been reconfigured (192.168.10.x addressing, ROS 2 Jazzy onboard, extra LiDAR stack).

Confidence key: **[official]** = DEEP Robotics manual or DeepRoboticsLab GitHub source. **[community]** = third-party repos that report the codes as tested on real robots, but not guaranteed for our firmware. Test community codes with the robot in open space and a hand on the remote.

## 1. Key sources

| What | Link | Notes |
|---|---|---|
| Lite3 LiDAR user manual (PDF) [official] | https://cdn.robotshop.com/media/D/DER/RB-Der-10/pdf/DeepRobotics-Lite3-LiDAR-User-Manual.pdf | Specs, gaits, app controls, safety |
| Lite3 Pro user manual (PDF) [official] | https://cdn.robotshop.com/media/D/DER/RB-Der-09/pdf/DeepRobotics-Lite3-Pro-User-Manual.pdf | Gait-by-terrain guidance, zeroing, fall recovery |
| DeepRoboticsLab GitHub org [official] | https://github.com/DeepRoboticsLab | All official code |
| Lite3_ROS (`transfer` package) [official] | https://github.com/DeepRoboticsLab/Lite3_ROS | ROS 2 ↔ UDP bridge; this is what the lab's `transfer_launch.py` and `/simple_cmd` come from. Branches: `ros2-foxy` (default), `ubuntu20`, `ubuntu18` (ROS 1) |
| Lite3_MotionSDK [official] | https://github.com/DeepRoboticsLab/Lite3_MotionSDK | Joint-level torque/position control in C++ (bypasses built-in gaits) |
| Lite3_rl_deploy [official] | https://github.com/DeepRoboticsLab/Lite3_rl_deploy | RL policy deployment, PyBullet/MuJoCo sim-to-sim and sim-to-real |
| rl_training [official] | https://github.com/DeepRoboticsLab/rl_training | Isaac Lab training (task `Rough-Deeprobotics-Lite3-v0`) |
| deep_robotics_model [official] | https://github.com/DeepRoboticsLab/deep_robotics_model | URDF / MJCF / USD of Lite3 (for RViz, sim) |
| lite3_ros2 (ROS 2 Humble driver) [community] | https://github.com/DarmawanRobotics/lite3_ros2 | Best-documented full command table, built from DEEP's *UDP Commands V1.1.0-0* doc; services for every gait/mode |
| lite3-sdk (pure Python UDP) [community] | https://github.com/infodriver/lite3-sdk | Zero-dependency Python control + web console; codes "live-verified" for stand/sit/velocity/telemetry |
| Lite3_UDP example [community] | https://github.com/EzioPeter/Lite3_UDP | Minimal UDP example |
| Classmethod intro article (JP) [community] | https://dev.classmethod.jp/articles/deeprobotics-lite3-intro/ | Good overview of versions, topics, sim pipeline |

## 2. Hardware specs

| Item | Value | Source |
|---|---|---|
| Size standing / sitting | 610 × 370 × ~400–496 mm / 680 × 370 × 205 mm | manual |
| Weight | 12 kg (Basic) to 13.5 kg (LiDAR) | manual, product page |
| Payload | 5 kg walking load (product page); course slides say 2.5 kg | product page / lab |
| Max slope | 40° (RUG Grip gait only) | manual |
| Max step height | 12 cm (RUG General), 15 cm (RUG H-Step), 18 cm (AI gait, needs activation) | manual |
| Speed | AI gait 0.8 m/s max. UDP velocity range: vx ±1.0 m/s, vy ±0.5 m/s, yaw ±1.5 rad/s | manual, UDP doc via lite3_ros2 |
| Battery | 28.8 V 4.4 Ah swappable, 1.5–2 h no-load, ~5 km range | manual |
| Compute | Motion host (ARM, runs gait controller) + perception host (Jetson Xavier NX on Pro/LiDAR) | manual |
| Sensors (factory Pro/LiDAR) | Wide-angle front camera, depth camera (RealSense), 2 ultrasonic (front/rear, 0.28–4.5 m), LiDAR on LiDAR version, IMU | manual |
| **Sensors on the SUTD robots** | Livox Mid-360 LiDAR, Orbbec Gemini 335 depth camera, Intel NUC 13 Pro computer, plus the stock RGB camera and front/rear proximity sensors. See [lite3-sutd-hardware.md](lite3-sutd-hardware.md) | course photo |
| Ports | 24/12/5 V power out, Ethernet, USB 3.0, HDMI | manual |

The lab slides' "~4 m/s top speed" doesn't match any manual figure. Plan around ≤1 m/s.

## 3. Software architecture

```
 Your code (ROS 2) ──/cmd_vel, /simple_cmd──▶ transfer node ──UDP 43893──▶ Motion host (gait controller)
                    ◀─/leg_odom2, /imu/data── (perception host) ◀─UDP 43897──
```

- The **motion host** runs DEEP's closed-source locomotion controller. It only understands UDP frames: a 12-byte header `code / value(size) / type`, plus an optional `double` payload. [official]
- The **transfer** node (Lite3_ROS) on the perception host converts ROS topics ↔ UDP. [official]
- The **Motion SDK** replaces the gait controller entirely with your own joint commands. This isn't needed for the challenge and is risky (the robot can fall).

### Topics from the official `transfer` node [official, from source]

| Direction | Topic | Type | Notes |
|---|---|---|---|
| pub | `/leg_odom` | `geometry_msgs/PoseWithCovarianceStamped` | leg odometry pose |
| pub | `/leg_odom2` | `nav_msgs/Odometry` | pose + velocity (used by `robot_goto_goal.py`) |
| pub | `/imu/data` | `sensor_msgs/Imu` | ~200 Hz |
| pub | `/joint_states` | `sensor_msgs/JointState` | 12 joints |
| pub | `/us_publisher/ultrasound_distance` | `std_msgs/Float64` | ultrasonic range |
| pub | `/handle_state` | `geometry_msgs/Twist` | remote joystick state |
| sub | `/cmd_vel`, `/cmd_vel_corrected` | `geometry_msgs/Twist` | **best-effort QoS**. x fwd, y left, angular.z left-positive (node negates internally). Sent as codes 320/325/321 (=0x140/0x145/0x141) |
| sub | `/simple_cmd` | `transfer_interfaces/MotionSimpleCMD` (`cmd_code, size, type`) | raw command, no payload |
| sub | `/complex_cmd` | `transfer_interfaces/MotionComplexCMD` (`cmd_code, size, type, data`) | raw command with a `double` |

**Velocity commands are only obeyed in navigation/auto mode** (`0x21010C03`, the lab's `lite3_auto`). In manual mode the remote drives. The robot falls back to damping/stop about 1 s after commands stop.

## 4. Command codes (send via `/simple_cmd` with `size: 0, type: 0` unless noted)

Example:
```bash
ros2 topic pub --once /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 0x21010C03, size: 0, type: 0}"
```
(`ros2 topic pub` may need the decimal value, for example `553716739` for `0x21010C03`. Check with `python3 -c "print(0x21010C03)"`.)

| Function | Code | Confidence |
|---|---|---|
| Navigation/auto mode (obey `/cmd_vel`) | `0x21010C03` | official (lab) |
| Manual mode (remote drives) | `0x21010C02` | official (lab) |
| Stand ↔ sit **toggle** | `0x21010202` | official (lab) |
| Soft emergency stop | `0x21020C0E` | community (UDP doc) |
| Stop current action | `0x21010C0B` (value 0, then 1) | community |
| Heartbeat (raw UDP only; ≥2 Hz) | `0x21040001` | community |
| Move mode / Pose mode | `0x21010D06` / `0x21010D05` | community |
| **Flat gait** slow / medium / fast / crawl (low body) | `0x21010300` / `0x21010307` / `0x21010303` / `0x21010406` | community (UDP doc) |
| **RUG gait** General (≤12 cm steps, ≤30°) | `0x21010401` | community (UDP doc) |
| **RUG gait** Grip (≤40° slopes, slippery floors) | `0x21010402` | community (UDP doc) |
| **RUG gait** H-Step / high step (≤15 cm steps) | `0x21010407` | community (UDP doc) |
| Reset to zero (sitting only) | `0x21010C05` | community |
| Keep stepping on / off | `0x21010C06` value -1 / 2 | community |
| Hello / dance / twist | `0x21010507` / `0x2101030C` / `0x21010204` | community |
| Pose axes (via `/complex_cmd`, double): body height / pitch / roll / yaw | `0x21010102` / `0x21010130` / `0x21010131` / `0x21010135` (in pose mode) | community |

Robot state report (UDP `0x0901`, 50 Hz) includes `basic_state` (1 sitting, 6 standing, 8 protection, 16 AI), `gait_state` (0 flat slow, 2 RUG general, 4 flat medium, 5 flat fast, 6 grip, 13 high step), battery, ultrasound, and body velocity. The official `transfer` node doesn't publish these. The community `lite3_ros2` driver publishes them as `/robot/state`. [community]

## 5. Network and access (factory defaults)

| Item | Value |
|---|---|
| Robot Wi-Fi | `YSC-JYML-xxxxx` (course calls it `ysc-…`); password on the robot label, often `12345678` |
| Motion host | `192.168.1.120` (Ethernet) / `192.168.2.1` (Wi-Fi); SSH `ysc` / `'` (single quote) |
| Perception host | `192.168.1.103` (course: "system computer" `.60+N`, "group computer" `.70+group`) |
| UDP ports | commands → motion host `43893`; state → `43897`; app channel `43899` |
| State destination | `~/jy_exe/conf/network.toml` on the motion host (`ip`, `ips`, `ports`). Only listed IPs receive telemetry |
| Restart motion program | `cd ~/jy_exe/scripts && sudo ./stop.sh && sudo ./restart.sh` |
| Front camera | RTSP `rtsp://192.168.1.120:8554/test` (H.264 720p) |

**Don't edit `network.toml` or restart the motion program on the course robots without TA approval.** The lab drivers depend on it.

## 6. What's possible for the challenge

**Connect and send commands.** Two levels:
1. High level (recommended): publish `/cmd_vel` and `/simple_cmd` on the lab's ROS 2 stack. Remember: auto mode first, best-effort QoS on `/cmd_vel`, publish at about 10–20 Hz continuously.
2. Raw UDP (Python, no ROS): `infodriver/lite3-sdk` style. This is useful for a quick test script but bypasses the lab's driver, so don't run it while another node is commanding the robot.

**Cross obstacles.** The built-in controller does the footwork. Your job is to **pick the gait before the obstacle** and approach slowly and squarely:
- Curbs, steps, stairs ≤12 cm, ramps ≤30°: RUG General (`0x21010401`).
- Steps 12–15 cm: RUG H-Step (`0x21010407`).
- Steep or slippery slopes up to 40°: RUG Grip (`0x21010402`).
- Low overhangs and tunnels: Flat crawl (`0x21010406`) lowers the body, or use body height in pose mode.
- Flat ground: Flat medium/fast for speed.
- 18 cm steps need the AI gait, which is locked behind an activation key. Assume it isn't available unless the course says otherwise.
- Gait switches are not accepted in the AI state, and some need the robot standing still. Stop, switch, wait about 1 s, then move.
- The manual's general cautions: nobody stands below stairs or slopes the robot is crossing, and keep ≥1 m clearance.

**Dynamic navigation.** The robot has no onboard path planner exposed to us apart from the course's Nav2 stack (`lite3_launcher`). Built-in "Obstacle Avoidance" and "Auto Stop" (RealSense + ultrasonic, toggled from the app; `Jetson2App.cpp` starts `realsense_ros2.service` / `voa_ros2.service`) work only while driving with the remote. They aren't a planner. For dynamic obstacles: Nav2 with a rolling local costmap from the Mid-360 point cloud plus the Gemini 335 cloud for low obstacles close to the feet (the Mid-360 looks upward from −7°), with obstacle/voxel layers and clearing enabled. Tune the controller (DWB/MPPI) for the Lite3 velocity limits above. Leg odometry drifts, so localize with SLAM/AMCL against the map.

**Faster iteration without the robot.** Load the URDF from `deep_robotics_model` into RViz/Gazebo, or use the MuJoCo/PyBullet sim in `Lite3_rl_deploy`. Note that the sims only run joint-level control, not DEEP's built-in gaits, so `/cmd_vel` behaviour must still be tested on the real robot. A Nav2 stack can be tested in Gazebo with a generic diff/omni base standing in for the dog.

## 7. Open questions to confirm with the TAs / on the robot
- Firmware version and whether the RUG gait codes and H-Step are accepted from `/simple_cmd`. Test each once in open space.
- Whether AI gait (18 cm stairs) is activated on the course robots.
- Which topics the System Computer publishes for the Mid-360 (`/livox/lidar`?) and the Gemini 335, and whether a `/scan` exists. Check with `ros2 topic list`.
