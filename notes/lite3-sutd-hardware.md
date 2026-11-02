# SUTD Lite3 (unit 07): add-on hardware

Identified 2026-10-29 from caven's four photos of **Lite3 07** (Wi-Fi label `YSC-JYML-fk9ntu-5G`, battery `SPARE-07`, charger `CHG 07`) and the course slides (`ROS_Lab4.pdf` p.20, `ROS_Lab_Exercise4.pdf`). Companion to [lite3-capabilities.md](lite3-capabilities.md).

## What's on the robot

| # | Part (where) | Identification | Confidence |
|---|---|---|---|
| 1 | **Onboard computer** (black box, rear of the back) | **Intel NUC 13 Pro**. It runs **Proxmox** with LXC containers: a *System Computer* (drivers) and the *Group X* and *Group Y* computers you SSH into. | Confirmed by the course's labelled photo |
| 2 | **3D LiDAR** (finned body with a dome in a metal guard cage, on a black bracket at the **front** of the back, just behind the head) | **Livox Mid-360**. Power is 9–27 V DC, which matches the label on the unit. | Confirmed by the course's labelled photo |
| 3 | **Depth camera** (on top of the head) | **Orbbec Gemini 335** (stereo IR depth + RGB + IMU). | Confirmed by the course's labelled photo. My first guess, a RealSense D435, was wrong. |
| 4 | **Wide-angle RGB camera** (in the face) and **ultrasonic sensor** (below it) | Stock Lite3 parts. RTSP stream on the motion host; ultrasonic range 0.28–4.5 m, front and rear. | Stock |
| 5 | **White box with the "SUTD Temasek Laboratories" sticker** (middle of the back) | DEEP's own Lite3 **expansion/payload interface module** (its side is labelled 24V / 12V / 5V and Ethernet). TL's sticker is on top. It powers the add-ons from the robot battery and carries the Ethernet link to the motion host. | Medium-high (from the port labels) |
| 6 | **Finned aluminium box** (on top of the white box) | A potted **DC-DC converter** (step-down or step-up) feeding the NUC and LiDAR, wired through **WAGO 221 lever connectors** (grey/orange). Unbranded. | Medium. Its exact output voltage isn't visible. |

The LiDAR sits at the **front** of the back, right behind the head, not at the rear. Models were confirmed from the course's labelled photo (shared by caven, 2026-10-29). It also marks the proximity sensors: one front (below the RGB camera) and one rear.

## How it's wired together (from the course slides)

```
Robot Wi-Fi hotspot (192.168.1.x)  /  RI_network (192.168.10.x)
         │
 Proxmox host (NUC)       192.168.1.10   / 192.168.10.(50+robot)
 ├─ System Computer (LXC) 192.168.1.50   / 192.168.10.(60+robot)   ROS_DOMAIN_ID 60+robot
 │    LiDAR driver, camera driver, robot comms (transfer), ROS domain bridges
 │    `sudo systemctl restart lite3.service`, SSH only, don't modify
 ├─ Group X computer (LXC) 192.168.1.(70+group) / 192.168.10.(70+group)  ROS_DOMAIN_ID = group
 └─ Group Y computer (LXC)  (same scheme)
Lite3 motion host  192.168.1.120 (Ethernet), UDP 43893/43897
```

Robot 07 serves groups 13 and 14.

## Documentation for each add-on

Spec figures below are from the vendors' published datasheets as I recall them. Check them against the linked pages before relying on a number.

**Orbbec Gemini 335 (depth camera)**
- Product page and datasheet: https://www.orbbec.com/products/stereo-vision-camera/gemini-335/
- ROS 2 driver `orbbec_camera`: https://github.com/orbbec/OrbbecSDK_ROS2 (`v2-main` branch, supports Humble and Jazzy). Launch with `ros2 launch orbbec_camera gemini_330_series.launch.py`.
- SDK: https://github.com/orbbec/OrbbecSDK_v2. Docs: https://orbbec.github.io/docs/OrbbecSDKv2/
- Useful facts: active stereo IR, depth from about 0.1 m (best about 0.25–3 m, usable further outdoors), depth FOV about 90° × 65°, RGB camera and built-in IMU, USB 3. It works outdoors in sunlight better than structured-light cameras.
- Typical topics: `/camera/depth/image_raw`, `/camera/color/image_raw`, `/camera/depth/points` (with `enable_point_cloud:=true`). Check the real names with `ros2 topic list` on your Group computer.
- For the challenge, it sees low obstacles and step edges in front of the feet that the LiDAR misses (see the Mid-360 blind spot below). Feed its point cloud into the Nav2 local costmap as a voxel/obstacle layer, and use it to measure step height before switching gait.

**Livox Mid-360 (3D LiDAR)**
- Product page, specs and user manual: https://www.livoxtech.com/mid-360 (downloads tab)
- ROS 2 driver: https://github.com/Livox-SDK/livox_ros_driver2 (needs the SDK: https://github.com/Livox-SDK/Livox-SDK2)
- Useful facts: 360° horizontal × 59° vertical FOV (about −7° to +52°), so it **looks mostly upward** and can't see the ground close to the robot. Range about 40 m at 10% reflectivity, minimum range about 0.1 m, roughly 200k points/s at 10 Hz, non-repetitive scan pattern, built-in IMU. Default IP is 192.168.1.1XX (the last two digits of its serial number).
- Output: `livox_ros_driver2` publishes `/livox/lidar` (PointCloud2 or `livox_ros_driver2/CustomMsg`, depending on `xfer_format`) and `/livox/imu`. The course's System Computer already runs it.
- SLAM that works well with a Mid-360: FAST-LIO2 (https://github.com/hku-mars/FAST_LIO) or DEEP's own lightning-lm fork. For Nav2's 2D tools, use `pointcloud_to_laserscan`.

**Intel NUC 13 Pro / Proxmox**
- You don't need NUC docs to work. The key facts are the LXC layout above, that only one group drives at a time, and that you shouldn't run `sudo shutdown`.
- It has a 13th-gen Intel Core CPU (i5 or i7) and no NVIDIA GPU, so YOLO runs on the CPU. Use small models (YOLO26n at a low `imgsz`) or Intel OpenVINO export to keep the frame rate up.

**DC-DC converter and expansion module**
- No user-facing docs are needed. Don't unplug the WAGO connectors: they carry raw battery power.

## Implications for the challenge
- **Perception available:** a Mid-360 LiDAR (360°, good for SLAM and for seeing obstacles at body height and above, but blind to the ground close by), a forward Gemini 335 depth camera (low obstacles, step edges, close range), an RGB camera (colour cards / YOLO), and ultrasonic sensors (last-resort stop).
- **Dynamic navigation:** Nav2 local costmap from the LiDAR points (and the D435 cloud) with obstacle/voxel layers, plus a fast-updating rolling window. The global map comes from the course's SLAM.
- **Obstacle crossing:** the depth camera is the best sensor for measuring step height ahead, which decides which gait to switch to (see the gait table in lite3-capabilities.md).
- **Compute:** heavy nodes like YOLO can run on the NUC inside your Group LXC, but the NUC is shared by both groups and the drivers. Check CPU with `htop` before adding heavy models.
