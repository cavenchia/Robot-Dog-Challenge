# Lite3 official docs (DingTalk "Jueying Lite3 Development Guide"): what they say

> **Text version (2026-11-04):** the full guide as searchable Markdown, with figures, is in [`../lite3-development-guide/`](../lite3-development-guide/README.md). It also fills the blank Joint Performance and perception ROS-topic tables mentioned below.

Source: caven's screenshots of the DingTalk guide, saved in this folder (read 2026-11-02). Pages: main page, Motion Development Guide (V2.2.1-0), Perception Development Guide (V2.2.3-1), **Motion Host Communication Interface (V1.1.0-0, 2026-03-09)**, Venture Edition Motion Host SDK Mode (V1.0.0), Venture Edition Education & Research Kit Installation Manual (V0.0.1).

Readability: most pages are dark mode with dark grey text on near-black. After a contrast boost all text was readable. Gaps that are in the screenshots themselves: the Joint Performance table (torque/velocity) is blank, the perception "ROS topics" tables are blank (lazy-loaded), the SDK Mode page stops at "5. SDK Mode Disabled, step 2", and the main page's GitHub link titles are cut off.

**Caveat:** these docs describe the stock Lite3 Pro/LiDAR (Jetson Xavier NX perception host, RealSense D435i, ROS 1 Noetic / ROS 2 Foxy, 192.168.1.x). SUTD's unit 07 is rebuilt (NUC 13 Pro, Gemini 335, Mid-360, ROS 2 Jazzy, 192.168.10.x). The **motion host UDP protocol and command codes do apply**; perception-host paths, scripts and IPs mostly don't.

## 1. Command codes: now official
All gait/mode codes we had marked "community" in `notes/lite3-capabilities.md` are confirmed by the official Motion Host Communication Interface V1.1.0-0. Our `lite3_commands.py` values all match.

UDP: little-endian, to motion host port **43893**. Simple command = `{uint32 code, uint32 value(paramters_size), uint32 type=0}`. Complex = same head with type=1 + payload (doubles).

| Group | Command | Code | Notes |
|---|---|---|---|
| Heartbeat | | 0x21040001 | ≥2 Hz (raw UDP clients) |
| Basic | Stand/Sit toggle | 0x21010202 | |
| | STOP (soft e-stop) | 0x21020C0E | |
| | Reset to zero | 0x21010C05 | |
| | Enter AI / Exit AI | 0x21010528 / 0x2101052B | |
| Motion mode | Pose / Move | 0x21010D05 / 0x21010D06 | invalid in AI state |
| Gait (**only in move mode, not AI state**) | Flat slow / medium / fast | 0x21010300 / 0x21010307 / 0x21010303 | |
| | Flat crawl (toggle low crawl ↔ normal slow) | 0x21010406 | |
| | RUG Grip / General / H-Step | 0x21010402 / 0x21010401 / 0x21010407 | H-Step = "high-lift stepping" |
| Control mode | Navigation (obey perception host speed) / Manual | 0x21010C03 / 0x21010C02 | **navigation mode not supported in AI state** |
| Actions (not AI, standing/sitting) | Twist, Turn over, Moonwalk, Backflip, Hello, Long jump, Twist jump | 0x21010204, …205, 0x2101030C, 0x21010502, …507, 0x2101050B, 0x2101020D | |
| | Stop action | 0x21010C0B | send value 0 and 1 |
| Save data | | 0x21010C01 | saves last 100 s, then soft e-stop and quits motion program |
| Keep stepping | | 0x21010C06 | value -1 enable, 2 disable |
| Voice | | 0x21010C0A | values 0–22 (stand, sit, move, turn 90/180…); 0 stops |
| Speaker | | 0x2101030D | 0 off, 1 on, 2 query (reply 0x11050f08) |
| Perception settings (to motion host) | | 0x21012109 | value 0x00 all AI off, **0x20 auto-stop**, 0xC0 tracking |
| Perception settings (to perception host 192.168.1.103:43899) | Obstacle avoidance | 0x21012109 | value 0x40 |
| AI gaits (in AI state) | Basic / Fast / Jump / Stand | 0x2101052A / 0x2101052E / 0x21010529 / 0x2101052C | Jump & Stand only for posture, don't drive |
| AI actions | | 0x2101030E | 4 handstand (≤10 s), 64 backflip, 128 leap, 0 stop |

**Speed commands** (complex, type 1, double, navigation mode only): vx `0x0140` ±1.0 m/s, vy `0x0145` ±0.5 m/s, yaw rate `0x0141` ±1.5 rad/s.

**Axis commands** (joystick emulation, simple command with value in [-32767, 32767]): forward `0x21010130` (dead zone ±6553), lateral `0x21010131` (±12553), turn `0x21010135` (±9553), body height `0x21010102` (pose mode, ±20000). In move mode **and AI state** they drive the robot; send ≥20 Hz, robot stops after 250 ms without one (pose mode: returns to normal stance after 1 s).

Wide-angle camera RTSP: `rtsp://<motion host>:8554/test`. Front Ethernet IP 192.168.1.120, Wi-Fi 192.168.2.1. Motion host SSH `ysc` / `'`. Telemetry destination set in `~/jy_exe/conf/network.toml` (default only reports to the perception host).

## 2. Telemetry
- `0x0901` RobotStateUpload, 50 Hz: basic_state, gait_state, policy_state (AI gait), rpy (deg), rpy_vel, xyz_acc, pos_world (x, y, yaw), vel_world, vel_body, motion_state, battery_level, is_robot_need_move (1 = can't keep balance, stepping to recover), zero_position_flag, **ultrasound[2] = front/back distance in m (valid 0.28–4.50)**. Placeholder (invalid): touch_down_and_stair_trot, is_charging, error_state, task_state.
- gait_state values: 0 flat slow, 2 RUG general, 4 flat medium, 5 flat fast, 6 RUG grip, 13 RUG H-step, 12 moonwalk. policy_state: 0 AI basic, 16 jump, 18 stand, 20 fast. Appendix 2.2 lists every (basic, gait, motion) triple, e.g. (6,13,1) = stepping in H-Step.
- `0x0902` joint angles, `0x0903` joint velocities, 12 doubles each at 100 Hz. Joint order FL, FR, HL, HR × (HipX, HipY, Knee).

## 3. Perception-host ROS bridge (transfer / message_transformer)
Publishes: `leg_odom` (PoseWithCovarianceStamped), `leg_odom2` (Odometry), `joint_states`, `/imu/data`, `/handle_state` (Twist, the remote's sticks), `/us_publisher/ultrasound` (Float64). Subscribes: `cmd_vel`, `cmd_vel_corrected` (Twist), `simple_cmd` (transfer_interfaces/MotionSimpleCMD), `complex_cmd` (MotionComplexCMD). Twist: linear.x forward, linear.y lateral, angular.z yaw; other fields ignored. Robot only moves after "auto mode" is switched on.

## 4. Body and sensor geometry (stock robot)
- Body 548 × 370 mm, 11 kg incl. battery; top 74 mm / bottom 44 mm from body origin; hip spacing 349 mm (front–hind), 124 mm (left–right); foot track 328 mm. Leg: hip offset 102 mm, upper 200 mm, lower 210 mm, foot radius 20 mm, 1.12 kg per leg.
- Joint frames: HipX at (±0.1745, ±0.062, 0) m from body centre; HipY +0.0985 lateral; knee −0.20; foot −0.21.
- Stock sensor poses vs body: IMU (5, 0, 0) mm; depth camera (252.28, −0.5, 74.10); Mid-360 (186.78, 0, 124.98); RoboSense (203.3, 0, 129.06). SUTD's mounts differ, so still measure unit 07, but these are good priors for the sim and URDF.
- Protection: overheating → stops and lies down; fall detection → damps joints. Logs in `/jy_exe/data` (SAVE DATA in app).

## 5. Vendor navigation stack (reference only)
- Mapping: faster-lio → pcd2grid → map_server (ROS 2), keep ≥0.5 m from walls and turn slowly while mapping. Localisation: hdl_localization against a saved PCD. Navigation: Nav2 (`dr_nav2/config/lite_nav2.yaml`); only points above a height threshold count as obstacles (to ignore the body).
- Waypoint pipeline lets you tag each waypoint with a gait: even slow / even medium / **uneven high step**, the same idea as our crossing skills.
- This stack relies on a **pre-built map**, which the challenge bans. faster-lio (or FAST-LIVO2) is still useful for live odometry/mapping.
- People tracking: YOLOv8 + DeepStream + TensorRT on the Xavier NX, ~20 fps detect, ~10 fps track. Needs a Jetson GPU, so not on SUTD's NUC.

## 6. Venture Edition kit and SDK mode
- Kit = NVIDIA AGX Orin 64G + Livox Mid-360 + RealSense D435i, running FAST-LIVO2 (`github.com/DeepRoboticsLab/fast-livo2-deep-robotics`, ROS 2 Humble, livox_ros_driver2 `msg_MID360_launch.py`). Config tips: set LiDAR IP in `MID360_config.json`, host IP in `host_net_info`; Mid-360 default 192.168.1.1xx.
- SDK mode replaces the built-in MPC controller with an RL policy (`sdk_deploy` / `Lite3_sdk_deploy`, `rl_deploy`), enabled from the gamepad app. Needs robot_server ≥2.4.23. Not needed for the challenge and risky: we should stay on the built-in gaits.

## 7. What this changes for us
1. All our gait codes are official. Add a **Move mode (0x21010D06)** command before gait switches, since gaits only change in move mode.
2. **AI gait can't take /cmd_vel** (no navigation mode in AI state). It can be driven by axis commands at ≥20 Hz, which might be a way to try the AI gait on stairs. That's untested and should only be tried with care.
3. **Curtains:** make sure the built-in auto-stop (0x21012109 value 0x20) and obstacle avoidance (0x40) are off, or the dog may refuse to push through. Front ultrasound (0.28–4.5 m) gives a cheap extra "something soft/close ahead" signal.
4. Telemetry gives gait confirmation (gait_state), body pitch/roll for stair progress, and `is_robot_need_move` for slip detection. That's only if the SUTD bridge forwards 0x0901 (check `ros2 topic list`).
5. Speed limits: vx ±1.0, vy ±0.5, yaw ±1.5. Our crossing speeds (0.08–0.10 m/s) are fine.
