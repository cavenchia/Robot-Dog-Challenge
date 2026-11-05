# Lite3 Venture Edition Education and Research Kit Installation Manual

**Last Updated：**2026-07-06

**Document Version: V0.0.1**

---

# 1Kit Introduction

## 1.1Kit Overview

This kit is an optional accessory pack for the Lite3 Venture Edition and includes a computing module pack, a LiDAR pack, a depth camera pack, a set of screws and a documentation pack. Users may choose whether or not to include LiDAR in their kit; the two available options are as follows.

| **Parts Kit** | **Optional LiDAR** | **No LiDAR** |
|---|---|---|
| Computing module pack | 1 | 1 |
| LiDAR pack | 1 | / |
| Depth camera pack | 1(Excludes camera structural components) | 1 |
| Screw pack | 1 | 1 |
| Documentation pack | 1 | 1 |

The red section is the computing module kit, the yellow section is the Lite3 Venture Edition feature box, and the green section is the LiDAR + depth camera sensor kit.

![Figure 0](../images/05-venture-education-research-kit-installation-manual_0.png)

## 1.2 Parts List

<table>
<tr><td>**Category**</td><td>**Contents**</td><td>**Description**</td><td>**Image**</td></tr>
<tr><td rowspan="7">Computing module pack</td><td rowspan="2">Hardware</td><td>NVIDIA AGX ORIN 64G</td><td>*(Figure 1 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*</td></tr>
<tr><td>Spoofer</td><td>*(Figure 2 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*</td></tr>
<tr><td rowspan="3">Structural components</td><td>AGX-orin Adapter</td><td>*(Figure 3 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*</td></tr>
<tr><td>Lite3-AGX Orin Adapter Board</td><td>*(Figure 4 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*</td></tr>
<tr><td>Rubber Protective Cover</td><td>*(Figure 5 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*</td></tr>
<tr><td rowspan="2">Wiring Harness</td><td>AGX Ethernet Cable</td><td>*(Figure 6 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*</td></tr>
<tr><td>Power Cable: DC Connector — XT30 Female Connector</td><td>*(Figure 7 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*</td></tr>
<tr><td rowspan="5">LiDAR pack</td><td rowspan="4">Hardware</td><td>LiDAR Linvo Mid 360</td><td rowspan="2">*(Figure 8 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*</td></tr>
<tr><td>Small Laser Mounting Plate</td></tr>
<tr><td>Laser Base Plate</td><td>*(Figure 9 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*</td></tr>
<tr><td>LiDAR Protection Mount</td><td>*(Figure 10 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*</td></tr>
<tr><td>Wiring Harness</td><td>M12 Connector 1-to-3 Data Cable</td><td></td></tr>
<tr><td rowspan="3">Depth camera pack</td><td rowspan="2">Hardware</td><td>Depth Camera D435i</td><td>*(Figure 11 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*</td></tr>
<tr><td>Camera Structural Components</td><td></td></tr>
<tr><td>Wire Harness</td><td>USB 3.0 AM-Type C 3.1 Cable</td><td>*(Figure 12 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*</td></tr>
<tr><td rowspan="8">Screw pack</td><td>M3*6</td><td>6</td><td></td></tr>
<tr><td>M3*8</td><td>10</td><td></td></tr>
<tr><td>M3*12</td><td>2</td><td></td></tr>
<tr><td>M3 Washer</td><td>2</td><td></td></tr>
<tr><td>M2.5*55</td><td>2</td><td></td></tr>
<tr><td>M4*10</td><td>1</td><td></td></tr>
<tr><td>M4*12</td><td>2</td><td></td></tr>
<tr><td>M5*10</td><td>4</td><td></td></tr>
<tr><td rowspan="4">Documentation pack</td><td rowspan="4">\</td><td>Kit Installation Instructions</td><td></td></tr>
<tr><td>Video Tutorials</td><td></td></tr>
<tr><td>Secondary Development Model</td><td></td></tr>
<tr><td>Product Manual</td><td></td></tr>
</table>

# 2Installation Guide

## 2.1Installation of LiDAR and Camera Modules

### 2.1.1Optional LiDAR + Depth Camera

① As shown in Figure a, use four M3×8 hex head screws to attach the LiDAR to the small LiDAR mounting plate. Make sure the LiDAR connector is facing the side of the mounting plate with the opening. The final assembly is shown in the figure on the right.

![Figure 13](../images/05-venture-education-research-kit-installation-manual_13.png)

![Figure 14](../images/05-venture-education-research-kit-installation-manual_14.png)

② Use two M3×6 hex head screws with washers to attach the depth camera to the laser base plate.

> **[Note]** With the camera's flat connector facing upward.

![Figure 15](../images/05-venture-education-research-kit-installation-manual_15.png)

③ Secure the small laser mounting plate to the laser base plate using two M3×8 bolts on the side closest to the camera and two M4×12 bolts on the side farthest from the camera. The installation is shown in the figure on the right.

![Figure 16](../images/05-venture-education-research-kit-installation-manual_16.png)

![Figure 17](../images/05-venture-education-research-kit-installation-manual_17.png)

④ Secure the laser module to the robot using two M3×8 bolts on the side closest to the camera and two M3×12 bolts on the side farthest from the camera. The installation is shown in the figure on the right.

![Figure 18](../images/05-venture-education-research-kit-installation-manual_18.png)

![Figure 19](../images/05-venture-education-research-kit-installation-manual_19.png)

⑤ Install the LiDAR mounting bracket using four M5×10 bolts. The final assembly of the LiDAR and camera modules is shown in the image on the right.

![Figure 20](../images/05-venture-education-research-kit-installation-manual_20.png)

*(Figure 21 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*

### 2.1.2No LiDAR; depth camera available as an option only

This module is already installed on the robot dog at the time of purchase, so there is no need to install it again.

## 2.2Installation of Computing Modules

① Secure the Orin adapter plate to the robot using one M4×10 bolt and two M3×8 bolts.

![Figure 22](../images/05-venture-education-research-kit-installation-manual_22.png)

![Figure 23](../images/05-venture-education-research-kit-installation-manual_23.png)

② Use M2.5×55 long bolts to secure the NVIDIA AGX ORIN 64G to the AGX-orin adapter, and install the rubber protective sleeve. The result is shown in the image on the right.

> **[Note]** Align the adapter with the AGX connector as shown in the diagram; the side of the adapter with the wider spacing between the mounting tabs should correspond to the side of the AGX module with more ports.

![Figure 24](../images/05-venture-education-research-kit-installation-manual_24.png)

![Figure 25](../images/05-venture-education-research-kit-installation-manual_25.png)

③ Use four M3×6 bolts to connect the AGX-orin adapter and the orin adapter plate, securing the module to the robot dog. To facilitate subsequent wiring, before securing the AGX module, first plug the AGX network cable (short white cable) and power cable (short black cable) into the robot dog’s rear ports, as shown in the figure on the right.

![Figure 26](../images/05-venture-education-research-kit-installation-manual_26.png)

*(Figure 27 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*

## 2.3Wire Harness Connections

① Connect one end of the AGX Ethernet cable (short white cable) to the Ethernet port on the robot dog’s function box, and the other end to the Ethernet port on the AGX module; connect one end of the AGX power cable (short black cable) to the power port on the robot dog’s function box, and the other end to the power port on the AGX module.

② Insert the spoofer into the corresponding port on the AGX module.

![Figure 28](../images/05-venture-education-research-kit-installation-manual_28.png)

![Figure 29](../images/05-venture-education-research-kit-installation-manual_29.png)

③ Insert the Type-C end of the USB 3.0 AM-TYPE C3.1 cable (black, long cable) into the camera’s port and secure it with a bolt; insert the USB end into the USB port on the AGX module.

![Figure 30](../images/05-venture-education-research-kit-installation-manual_30.png)

![Figure 31](../images/05-venture-education-research-kit-installation-manual_31.png)

④ Connect the single end of the 1-to-3 cable to the LiDAR and tighten it securely. At the three-prong end, connect the Ethernet cable to the Ethernet port on the robot dog’s function box, connect the XT30 power cable to the 24V power port on the robot dog’s function box, and the user may configure the remaining function cable as desired.

![Figure 32](../images/05-venture-education-research-kit-installation-manual_32.png)

*(Figure 33 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*

The assembly of the LiDAR, camera, and computing module kit is now complete.

# 3Get Started

For a complete guide to accessory installation, reproducing the SLAM algorithm project, and deploying it on a physical device, please refer to the following video tutorials

## 3.1Installation and Connection Testing of Related Software

### 3.1.1Installing the AGX Orin Computing Module

To install and use the AGX Orin Developer Kit, please refer to the official getting-started guide:

*(Figure 34 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*

Getting Started with Jetson AGX Orin Developer Kit

### 3.1.2LiDAR and Depth Camera Testing

① Install RealSense Viewer and Livox Viewer on the control computer. See the links below for the installation addresses and official user guides:

librealsense（including RealSense Viewer）：[https://github.com/realsenseai/librealsense](https://github.com/realsenseai/librealsense)

Livox Viewer：[https://www.livoxtech.com/downloads](https://www.livoxtech.com/downloads)

② Unplug the Ethernet port and USB port of the 1-to-3 splitter cable from the computing module and plug them into your personal computer.

③ Launch RealSense Viewer to test whether the depth camera images are displayed correctly.

*(Figure 35 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*

④ Launch Livox Viewer and select the Ethernet IP address in the upper-left corner of the interface.

![Figure 36](../images/05-venture-education-research-kit-installation-manual_36.png)

When the LiDAR is functioning normally, it displays as shown in the figure below. You can move an object near the robot dog to observe whether the LiDAR image changes as expected.

![Figure 37](../images/05-venture-education-research-kit-installation-manual_37.png)

Record the LiDAR's IP address from the command line window.

![Figure 38](../images/05-venture-education-research-kit-installation-manual_38.png)

⑤ After confirming that the sensor is working properly, reconnect the Ethernet port and USB port to the AGX computing module.

## 3.2Compiling the FAST-LIVO2 Sample Project

### 3.2.1Remote Connection

Use NoMachine ([https://www.nomachine.com/](https://www.nomachine.com/)) to connect to the AGX computing module.

### 3.2.2Downloading the Repository and Compiling Livox-SDK2

① git clone repository

```shell
git clone https://github.com/DeepRoboticsLab/fast-livo2-deep-robotics.git
cd fast-livo2-deep-robotics
```

② Compiling Livox-SDK2

```shell
cd fast-livo2-deep-robotics/src/Livox-SDK2
mkdir build && cd build
cmake .. && make -j
sudo make install
```

### 3.2.3 Install librealsense and realsense-ros

① install librealsense

Please refer to the following documentation to install Intel RealSense on the AGX computing module:

[https://github.com/realsenseai/librealsense/blob/master/doc/libuvc_installation.md](https://github.com/realsenseai/librealsense/blob/master/doc/libuvc_installation.md)

If you encounter any issues, please refer to section 2.2.1 of the following document, which lists solutions to common problems:

[https://github.com/DeepRoboticsLab/fast-livo2-deep-robotics](https://github.com/DeepRoboticsLab/fast-livo2-deep-robotics)

② install realsense-ros

Please follow the instructions in the document below to install the software: [https://github.com/realsenseai/realsense-ros](https://github.com/realsenseai/realsense-ros)

For example:

```shell
sudo apt -y install ros-humble-realsense2-*
```

If running the following command produces a reasonable visualisation, this indicates that the installation was successful:

```shell
ros2 launch realsense2_camera rs_pointcloud_launch.py
```

### 3.2.4Compiling FAST-LIVO2

① Install the required ROS 2 packages

```shell
sudo apt update
sudo apt -y install ros-humble-pcl-ros ros-humble-compressed-image-transport ros-humble-sophus
```

② Compiling FAST-LIVO2

```shell
cd fast-livo2-deep-robotics/src/livox_ros_driver2/
source /opt/ros/humble/setup.bash
./build.sh humble
```

③ Verification package

```shell
cd fast-livo2-deep-robotics
source install/setup.bash
ros2 pkg list | grep livo
```

The expected output should include `fast_livo` and `livox_ros_driver2`.

④ Configuration changes

- If you are using Mid-360, edit the configuration file `src/livox_ros_driver2/config/MID360_config.json`.
- If you are using the Mid-360s, edit the configuration file `src/livox_ros_driver2/config/MID360s_config.json`.

Make the following changes to the relevant configuration file:

1. Change your IP address

In `lidar_configs`, change the `ip` to the lidar IP address recorded in section 3.1.2.

Set the host address in `host_net_info`, ensuring that the address begins with 1, as shown in the figure below.

*(Figure 39 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*

2. Adjust the `width` and `height` of the image input.

*(Figure 40 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*

3. Change the topic name.

*(Figure 41 is missing from this export (also missing from the HTML). See the official DingTalk guide.)*

After the changes are made:

- If you are using Mid-360, run:

```shell
ros2 launch livox_ros_driver2 rviz_MID360_launch.py
```

- If you're using Mid-360s, run:

```shell
ros2 launch livox_ros_driver2 rviz_MID360s_launch.py
```

If you can see the LiDAR points in RViz, it means FAST-LIVO2 has compiled successfully.

### 3.2.5Running FAST-LIVO2 via ROS2 bag

① Retail_Street Dataset Download

You can download the ROS2 dataset from the original FAST-LIVO2 (Retail_Street.bag) via the following link:

[https://drive.google.com/drive/folders/15RL0__M6ZcCCf0qx8_IM40qhhoPoYnNf?usp=drive_link](https://drive.google.com/drive/folders/15RL0__M6ZcCCf0qx8_IM40qhhoPoYnNf?usp=drive_link)

> **[Note]** The original dataset is in ROS1 format. We have converted it to ROS2 format. If you encounter any issues, please refer to Chapter 3 of the following documentation:
> [https://github.com/DeepRoboticsLab/fast-livo2-deep-robotics](https://github.com/DeepRoboticsLab/fast-livo2-deep-robotics)

② Run the Algorithm

```shell
cd fast-livo2-deep-robotics
source install/setup.bash
ros2 launch fast_livo mapping_avia.launch.py use_rviz:=True
```

③ Initial Data Set

Go to the location where the dataset is downloaded and open a new terminal:

```shell
source install/setup.bash
ros2 bag play Retail_Street.db3
# Use the spacebar to play/pause
```

This will start the mapping process and visualize it using RViz.

### 3.2.6Running FAST-LIVO2 on Lite3

Modify the configuration and recompile (see steps ④ and ② in Section 3.2.4), then open three terminal windows and run the following code in each one to run FAST-LIVO2 on Lite3:

```shell
# 1
cd fast-livo2-deep-robotics
source install/setup.bash
# For the Mid-360, use msg_MID360_launch.py
# For the Mid-360s, use msg_MID360s_launch.py
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

```shell
# 2
cd fast-livo2-deep-robotics
source install/setup.bash
ros2 launch realsense2_camera rs_launch.py enable_rgbd:=false enable_sync:=false align_depth.enable:=false enable_color:=true enable_depth:=false
```

```shell
# 3
cd fast-livo2-deep-robotics
source install/setup.bash
ros2 launch fast_livo mapping_avia.launch.py use_rviz:=True
```
