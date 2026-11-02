# Lab exercises summary (Intelligent Robotics, SUTD EPD 30.119)

Source: `C:\Users\caven\Documents\Robot dog challenge\class lab exercises\` (10 PDFs, all read in full on 2026-10-29).

The course's lab track is: weekly lab exercises, a spot test (coding assessment), and a **robotics competition (course project)**. The labs build up from Linux/ROS 2 basics to autonomous navigation and a patrol mission on the **DEEP Robotics Lite3** quadruped (the "robot dog"). All submissions go through eDimension, usually by the end of that week.

| Session | Files | Topic |
|---|---|---|
| 1 | `ROS_Lab1 Slides.pdf`, `ROS_Lab_Exercise1.pdf` | Linux, lab access, ROS 2 basics |
| 2 | `ROS_Lab2_2026.pdf`, `ROS_Lab_Session2.pdf` | Computer vision (OpenCV, YOLO, HSV colour control), no ROS |
| 3 | `ROS_Lab_3.pdf`, `ROS_Lab_Exercise3.pdf`, `ROS_Lab_Exercise3 - part_2.pdf` | ROS packages/nodes, YOLO in ROS, dynamic params, first Lite3 driving |
| 4 | `ROS_Lab4.pdf`, `ROS_Lab_Exercise4.pdf` | Nav2: SLAM mapping + autonomous navigation on Lite3 (indoor) |
| 5 | `ROS_Lab_Exercise5.pdf` | Outdoor mapping/navigation + **Drain Patrol Mission** |

## Environment and materials
- Ubuntu 22.04 + **ROS 2 Humble** on per-group virtual computers (VCs); the Lite3 onboard computer runs **ROS 2 Jazzy**.
- Lab Wi-Fi `RI_network`. 16 groups, each split into mini groups A/B. VC IP = `192.168.10.(100 + group)` for A, `(120 + group)` for B. Default ROS_DOMAIN_ID = last two digits of the IP.
- Access methods: Remote Desktop (GUI), File Browser on port 8080, SSH, VS Code Remote SSH. Default credentials are in the PDFs; you're told to change them.
- Session 2 runs on your own laptop: Python venv, `opencv-python`, `ultralytics` (YOLO26n), `playsound3`, lab zip from Google Drive. Kit per group: USB webcam, red card, yellow card.
- Lite3 specs: 13.5 kg, 2.5 kg payload, 40° slope, 18 cm stairs, ~4 m/s top speed, 1.5–2 h battery.
- One Lite3 per two groups (Robot N = groups 2N−1 and 2N). Robot group computer IP: `192.168.10.(70 + group)` (or `192.168.1.(70 + group)` on the robot's own hotspot outdoors). System computer (drivers, SSH only): `.(60 + robot number)`.

## Session 1: Intro to Linux & ROS 2
- **Ex I:** Remote-desktop into your VC, open System Monitor, confirm 8 cores / 4 GB RAM. Submit a screenshot.
- Mini exercise: `sudo apt install python3` over SSH; change VC password with `passwd`.
- **Ex II:** Run `demo_nodes_cpp` talker/listener; inspect with `ros2 node list/info`, `ros2 topic list/info/echo`; measure rate with `ros2 topic hz /chatter`. Submit a PDF with a talker/listener screenshot and the publish rate.
- **Ex III:** Set matching `ROS_DOMAIN_ID` in `.bashrc` so mini group A's talker reaches group B's listener. Submit a video on two laptops.
- **Ex IV:** Instructor publishes `/camera/image_raw` (v4l2_camera); view it in `rqt` Image View and check `rqt_graph`. Submit a video.

## Session 2: Robot perception with computer vision (laptop only)
Theme: pixels → perception → action.
- **Ex I (OpenCV):** In `opencv_basic.py`, resize to 320×240, convert to grayscale, extract the blue channel, decode a QR code (expected message: "search and rescue"). Submit a screenshot of the four windows plus output.
- **Ex II (YOLO):** `object_detection_yolo.py` with pretrained YOLO26n on a webcam. Experiment with `imgsz` (320/640/1280), `conf` (0.1/0.25/0.9), camera index, and distance/angle/occlusion/lighting. Submit a 10 s video at `imgsz=320`.
- **Ex III (HSV colour control):** `vision_based_control_simple.py` thresholds red/yellow/green, splits the frame into LEFT/CENTRE/RIGHT and outputs LEFT/RIGHT/FORWARD/STOP with optional voice. One student plays the "robot". Tune `INFERENCE_INTERVAL`, `CENTRE_RATIO`, `MIN_OBJECT_AREA`. Submit one PDF per group: a screenshot and 2–3 sentences on which parameter mattered most and why.
- Discussion points: commands are too coarse (use PID/continuous steering), latency, target loss (search behaviour), false targets, lighting, flicker at region boundaries.

## Session 3: ROS basics + Lite3 quadruped
- Build the `ros_session3_ws` workspace, `ros2 pkg create` (ament_python), `colcon build`, `source install/setup.bash`.
- **Ex I:** Screenshots of the packages and `ros2 run my_pkg_2 my_node`; change its message to "Welcome to ROS2"; explain `colcon build` vs `--symlink-install`.
- YOLO in ROS: `object_detection_yolo_ros2.py` subscribes to `/image_raw/compressed` (CompressedImage, `qos_profile_sensor_data`) and publishes `/phone_presence` (Bool). Package it as `ros_vision_pkg` with entry point `my_yolo`; run it under a namespace such as `/grp_1a`.
- Dynamic parameters: `hsv_mask_viewer_ros2.py` (`my_hsv`), tuned live in rqt Dynamic Reconfigure.
- **Ex II:** Screenshot YOLO detecting a human; modify the node to publish a human count (Int) on `/n_humans` (COCO class "person"); explain QoS and its three main policies, plus the defaults of `qos_profile_sensor_data` and why they suit sensors.
- Lite3 handling: insert the battery (aim for over 50%), double-press to power on, use the DEEP Robotics app with the handheld controller, rotate the legs to calibrate, then stand. **You must calibrate in manual mode after every power cycle.** Sit the robot when idle.
- ROS control: SSH to the robot, `ros2 launch transfer transfer_launch.py`, then publish on `/simple_cmd` (`transfer_interfaces/msg/MotionSimpleCMD`): `0x21010C03` = Navigation/auto mode, `0x21010C02` = manual, `0x21010202` = stand/sit toggle.
- Keyboard teleop: `teleop_twist_keyboard` with max speed reduced to about 0.3 m/s; try holonomic mode.
- Go-to-goal: `robot_goto_goal.py` in `ros_lite3_pkg` (`lite3_goal`) drives to a relative `[x, y, yaw]` using `/leg_odom2`, e.g. `-p goal_x:=1.5 -p goal_y:=0.5 -p goal_yaw:=30`. Needs 3 m of clearance.
- **Ex III (written):** explain the controller maths; which velocity topic and message type it uses; the message types of `/leg_odom` and `/leg_odom2`; the purpose of goal tolerances; why it uses a timer and what goes wrong at 1 Hz instead of 20 Hz.
- Charging: charge in the robot (preferred) or on the dock, only with the robot off and sitting.
- Part 2 PDF is a corrected re-issue: it uses `ssh user@192.168.10.(70 + id)` instead of the part 1 `bst@192.168.10.(50 + id − 1)`. Follow part 2.

## Session 4: Nav2 navigation & SLAM (indoor)
- Theory: perception (LiDAR and costmaps with inflation), localization (odometry drift, map→odom TF, AMCL vs SLAM), planning (global planner_server vs local controller_server with their own costmaps).
- Modes: run `lite3_auto` / `lite3_manual` on the group computer (aliases for the `/simple_cmd` messages). Only one group may control the robot at a time. Return to manual when done.
- **Ex I (SLAM):** `ros2 launch lite3_launcher lite3.launch.py slam:=True`, view `/map` in RViz with fixed frame `map`, drive around, then save with `map_saver_cli --free 0.196 -f dyson_studio_map` in `~/ros2_ws/src/lite3_launcher/maps/` and rebuild. Submit a mapping video.
- **Ex II (Nav):** launch with `map:=…/dyson_studio_map.yaml`, set the Map display durability to Transient Local, use 2D Pose Estimate then 2D Goal Pose. Submit a video showing RViz goals and the real robot moving. The default map can be set at line 56 of the launch file.
- Troubleshooting: restart drivers with `sudo systemctl restart lite3.service` on the system computer, inspect with `tmux a`, or `sudo reboot`. Tell the other group first.

## Session 5: Outdoor navigation + Drain Patrol Mission (closest to the project)
- Use the robot's own hotspot `ysc-…` rather than RI_network; IPs become `192.168.1.x`.
- Ex I/II repeat session 4 outdoors (map name `outdoor_map`).
- **Ex III, Drain Patrol** at Parcel-D: patrol along a drain and stop and sit when a colour card is detected.
  1. Map the patrol area and launch Nav2 with that map.
  2. Get waypoints: drive to each point and read the pose with `ros2 run tf2_ros tf2_echo map base_link`. Enter them as a flat `[x1, y1, x2, y2, …]` list in `~/ros2_ws/src/drain_patrol/config/config.yaml`.
  3. Tune the `hsv_object_detection` thresholds with `scripts/hsv_picker.py` and Dynamic Reconfigure. Save and load with `ros2 param dump/load`.
  4. Run: initial pose, then `ros2 run hsv_object_detection detector`, then `ros2 launch drain_patrol drain_patrol.launch.py`, then `lite3_auto`.

## Details only in the images (second pass, 2026-10-29)
The first pass read only the PDF text. On the second pass I rendered every page and looked at the diagrams, screenshots and code images. Sessions 1 and 2 add nothing new. These are the details that matter:

**Robot system architecture** (Lab 4 slide 20, repeated in Exercise 4 page 2)

| Box | RI_network IP | Hotspot IP | ROS_DOMAIN_ID |
|---|---|---|---|
| Proxmox host (the NUC) | 192.168.10.(50 + robot) | 192.168.1.10 | – |
| System Computer (LXC): LiDAR driver, camera driver, robot comms driver, ROS domain bridges | 192.168.10.(60 + robot) | 192.168.1.50 | 60 + robot |
| Group X / Group Y Computer (LXC): your code | 192.168.10.(70 + group) | 192.168.1.(70 + group) | group number |

- For **Robot 7 (groups 13 and 14)** that works out as: Proxmox .57, System Computer .67 (domain 67), group computers .83 and .84 (domains 13 and 14). The robot's sensors reach your group computer through the domain bridges.
- Exercise 5 page 11 says the hotspot System Computer is `192.168.1.(60 + robot)`, but the slide says `192.168.1.50`. Check both on the day.

**Lite3 hardware** (Lab 3 slide 18, labelled photo): onboard computer is an Intel NUC 13 Pro, 3D LiDAR is a Livox Mid-360, depth camera is an Orbbec Gemini 335. It also has an RGB camera and proximity sensors at the front and rear.

**Topics after `transfer_launch.py` bringup** (Exercise 3 part 2, page 8 screenshot): `/cmd_vel`, `/cmd_vel_corrected`, `/commands/joy_raw`, `/complex_cmd`, `/handle_state`, `/imu/data`, `/joint_states`, `/leg_odom`, `/leg_odom2`, `/simple_cmd`, `/tf`, `/us_publisher/ultrasound_distance`, and `/sensor_status/{imu,joint,lidar,odom,odom2,realsense,ultrasound}_isalive`. This was the session 3 bringup. Session 4 and later use `lite3_launcher` on the robot's own computers instead.

**Nav2 setup** (Lab 4 slides 15 and 16): of the planner and controller tables, only **NavFn** (planner) and **MPPI** (controller) are boxed in red. That is probably what `lite3_launcher` uses, but it's a guess until you check the launch/params files. The default map is set by `map_name` on line 56 of `lite3.launch.py`.

**`drain_patrol` config** (Exercise 5 page 8 screenshot, `~/ros2_ws/src/drain_patrol/config/config.yaml`, node `waypoint_follower`):
- `waypoints` is a flat `[x1, y1, x2, y2, …]` list in the map frame (example: `-1.649, 4.401, 2.0, 0.0, 2.0, 1.5, 0.0, 1.5`). A virtual start waypoint is taken from the robot's pose.
- `global_frame: map`, `robot_frame: base_link`, `goal_tolerance: 0.15` m.
- `heading_error_threshold: 0.5` rad (~29°) and `cross_track_error_threshold: 0.3` m. Forward motion stops to re-align when either is exceeded, then resumes below threshold × `alignment_resume_ratio: 0.5`.
- `max_vel_x: 0.4`, `max_vel_y: 0.2` m/s, `max_vel_theta: 0.6` rad/s.
- P gains: `k_forward: 1.0`, `k_cross_track: 1.0`, `k_heading: 1.5`. `control_rate: 20.0` Hz.
- **It is a straight-line P controller between waypoints that reads the robot pose from TF. It does not use Nav2's planner, so it does not avoid obstacles.** The page 10 diagram shows the data flow: LiDAR → localization → drain_patrol, and camera → hsv_object_detection → detection result → drain_patrol → motor controller.

**YOLO ROS node** (Exercise 3 page 9 code): `YOLO("yolo26n.pt")`, `imgsz=640`, `conf=0.25`, `device="cpu"`. It subscribes to `CompressedImage` with `qos_profile_sensor_data` (best effort, keep latest), and COCO class 67 is "cell phone".

**Robot light codes** (Exercise 3 part 2, page 14 table)
- Normal: blue moving = starting; blue breathing = waiting for the app; blue solid = sitting; white breathing = moving; white flashing twice = changing gait/mode; white flashing = fallen and getting up; blue+purple moving = performing an action.
- Abnormal: yellow = battery under 35%; red solid = under 20% (charge now); yellow/red alternating = app disconnected; red flashing medium = joints overheated (let it cool); red flashing fast = joint overcurrent.

## Things worth knowing for the challenge
- The provided building blocks are `lite3_launcher` (SLAM/Nav2 bringup), `drain_patrol` (waypoint following), `hsv_object_detection`, the YOLO ROS node pattern, and `robot_goto_goal.py` (odometry go-to-goal).
- `drain_patrol` cannot plan around obstacles, so the challenge's dynamic navigation planning will need Nav2 goals (e.g. waypoint following through Nav2) or something else, not `drain_patrol` as it is.
- Recurring weak points the labs flag: leg odometry drifts over distance (use SLAM/AMCL), HSV detection is lighting-sensitive, coarse commands cause oscillation, and the robot needs a behaviour for when it loses the target.
- Operational rules: calibrate after each power-up, share control with the paired group, keep a spotter, keep speeds low, and return to manual mode when done.
