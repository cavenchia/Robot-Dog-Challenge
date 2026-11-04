# Lite3 Development Guide (official, text version)

This is a text export of the official DEEP Robotics **"Jueying Lite3 Development Guide"** (the DingTalk guide), added by caven on 2026-11-04. It is the same guide as the screenshots in [`../lite3-official-docs/`](../lite3-official-docs/), but as searchable Markdown. Two gaps in the screenshots are filled here: the Joint Performance table and the perception ROS topic tables.

Our own summary of what matters for the challenge is in [`../lite3-official-docs/lite3-docs-summary.md`](../lite3-official-docs/lite3-docs-summary.md). Read that first.

> **Caveat:** these docs describe the stock Lite3 Pro/LiDAR (Jetson Xavier NX perception host, RealSense, ROS 1 Noetic / ROS 2 Foxy, 192.168.1.x). SUTD's unit 07 is rebuilt (NUC 13 Pro, Orbbec Gemini 335, Livox Mid-360, ROS 2 Jazzy, 192.168.10.x). The **motion host UDP protocol and command codes apply to us**. Perception-host scripts, paths and IPs mostly don't.

## What's in here

| File | Version | What it covers | Useful to us? |
|---|---|---|---|
| [01 Motion Development Guide](markdown/01-motion-development-guide.md) | V2.2.1-0 (2026-03-28) | Body, joint and sensor coordinate frames, body/leg/joint specs, joint limits and torques, logs, overheat and fall protection, Motion SDK and RL overview | **Yes**: sensor offsets (match our live TFs), joint limits, protection behaviour |
| [02 Perception Development Guide](markdown/02-perception-development-guide.md) | V2.2.3-1 (2026-01-20) | Remote desktop, ROS version switch, RealSense camera, `message_transformer` (ROS ↔ UDP), people tracking, LiDAR SLAM and navigation for ROS 1 and ROS 2 | Partly: `message_transformer` topics (`/leg_odom`, `/imu/data`, `/joint_states`, `/cmd_vel`). The SLAM/nav stack is the stock one, not ours |
| [03 Motion Host Communication Interface](markdown/03-motion-host-communication-interface.md) | V1.1.0-0 (2026-03-09) | UDP protocol (port 43893), every command code (gaits, modes, actions, speed, axis), robot state upload (0x0901) and joint data, status lookup table | **Yes, most important**: source of the codes in `lite3_commands.py` |
| [04 Venture Edition Motion Host SDK Mode](markdown/04-venture-motion-host-sdk-mode.md) | V1.0.0 (2026-07-06) | SSH to the motion host, installing the SDK service, turning SDK (RL) mode on and off, running `lite3_sdk_deploy` | No, Venture Edition only. Don't try it on the course dog |
| [05 Venture Edition Education & Research Kit](markdown/05-venture-education-research-kit-installation-manual.md) | V0.0.1 (2026-07-06) | Mounting the AGX Orin, LiDAR and camera kit, wiring, building and running FAST-LIVO2 | Background only: our kit is different, but the FAST-LIVO2 steps may help |

Other files:

- [`Lite3_Development_Guide.html`](Lite3_Development_Guide.html) is all five documents in one self-contained page with images inlined (4.3 MB). Download it and open it in a browser. GitHub won't render it.
- [`images/`](images/) holds the figures the Markdown files link to. `05-…_table.png` is the parts-list table from document 05.

## Where to look for common questions

| Question | Look in |
|---|---|
| Gait, mode and action command codes | 03, sections 1.2.2 to 1.2.14 |
| Speed command limits (vx, vy, yaw) | 03, section 1.2.12 |
| Joystick-style axis commands and the 250 ms timeout | 03, section 1.2.3 |
| Reading robot state (basic state, gait, rpy, velocity) | 03, sections 1.3.1 and 2.2 |
| Sensor positions on the body | 01, section 1.1.3 |
| Joint limits, torque and speed | 01, section 1.2.4 |
| What happens when the robot overheats or falls | 01, section 1.4 |
| Stock ROS topics from the motion host | 02, section 5.1 |

## Known gaps in this export

Some figures were not captured: 12 in doc 02, 1 in doc 04 and 20 in doc 05 (mostly kit photos). Each missing one is marked in the Markdown with a note. The HTML version is missing the same figures. The text and tables are complete.
