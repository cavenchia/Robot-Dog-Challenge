# Motion Host Communication Interface

**Upadte Date:****2026-03-09**

**Version: V1.1.0-0**

---

# 1 UDP Commands

Communication with the motion host adopts UDP protocol, and the raw data is stored by little-endian.

When developers send messages to the motion host, the target port is 43893 and please refer to [Lite3_MotionSDK](https://github.com/DeepRoboticsLab/Lite3_MotionSDK/tree/main) section 4.1 to obtain the target IP.

By default, the motion host only reports data to the perception host. If developers need to receive data reported by the motion host, please refer to [Lite3_MotionSDK](https://github.com/DeepRoboticsLab/Lite3_MotionSDK/tree/main) section 4 and section 5 to connect to the motion host via SSH, modify the data receiving address to the static IP of the development host.

## 1.1Protocol Format

This section introduces the raw data format transmitted by UDP protocol. Based on whether complex data is carried, UDP commands can be divided into two categories: simple commands and complex commands.

### 1.1.1 Simple Commands

The format of a simple command is `[xxxx yyyy zzzz]`, with each letter representing a byte.

The raw data of a simple command is stored in CommandHead structure.

```cpp
struct CommandHead{
    uint32_t code;
    uint32_t paramters_size;
    uint32_t type;
};
```

`xxxx` represents the value of `CommandHead.code`, indicating the command code.

`yyyy` stands for the value of `CommandHead.paramters_size`, indicating the value of the command code. When the command code does not have a valid value, yyyy = 0.

`zzzz` refers to the value of `CommandHead.type`, used to differentiate various command type. The type value for simple command is 0, i.e., zzzz = 0.

```cpp
// Example Program
struct CommandHead command_head = {0};
command_head.code = 1;           // Command Code
command_head.paramters_size = 0;// Command Value
command_head.type = 0;           // Command Type
sendto(sfd,&command_head,sizeof(command_head), Target Address, Address Length)
```

### 1.1.2Complex Commands

Complex commands carry specific data content in the format of `[xxxx yyyy zzzz bbbbbbbb……]`, with each letter representing a byte.

The raw data for complex command is stored in `Command` structure.

```cpp
struct CommandHead{
    uint32_t code;
    uint32_t paramters_size;
    uint32_t type;
};

const uint32_t kDataSize = 256;

struct Command{
    CommandHead head;
    uint32_t data[kDataSize];
};
```

`xxxx` represents the value of `Command.head.code`, indicating the command code.

`yyyy` stands for the value of `Command.head.paramters_size`, indicating the length of `bbbbbbbb…….`

`zzzz` refers to the value of `Command.head.type`, used to differentiate various command type. The type value for complex command is 1, i.e., zzzz = 1.

`bbbbbbbb……` defines the value of `Command.data`, representing the data carried by the command.

Example of usage:

```cpp
// Example Program
int32_t to_be_send_data[64];
struct Command command = {0};
command.head.code = 52; // Command Code
command.head.paramters_size = sizeof(to_be_send_data);// Data Length
command.type = 1;         // Command Type
memcpy(&command.data,&to_be_send_data,sizeof(to_be_send_data));
sendto(sfd,&command,sizeof(command.head)+command.head.paramters_size, Target Address, Address Length);
```

### 1.1.3Receiving Complex Commands

Taking joint velocity as an example, the usage is as follows:

```cpp
struct RobotJointVel{
    double joint_vel[12];
}; // Take joint velocity as an example
struct CommandMessage{
    CommandHead command;
    uint8_t data_buffer[1024];
};
CommandMessage cm;
size_t recv_size = 0;
recv_size = recvfrom(server_fd,&cm,sizeof(cm),0,(sockaddr*)&client_addr,&sockaddr_in_size);
if(cm.command.type == 1){ // Check if it is a complex command
    if(recv_size == cm.command.paramters_size + sizeof(cm.command)){
        uint8_t* temp_values = new uint8_t[cm.command.paramters_size];
        memcpy(temp_values,cm.data_buffer,cm.command.paramters_size);
        if(cm.command.code == 0x0903){ // Check the command code and parse the data
            RobotJointVel *joint_vel = (RobotJointVel *)temp_values;
        }
    }
}
```

## 1.2 Control Command Set

Developers control the robot and achieve corresponding functions by directly sending commands to the motion host through UDP protocol. However, sending messages does not change the original control logic.

Jueying Lite3 can receive messages from multiple controllers at the same time. The command of "0x2*******" can be sent by multiple clients, but the downstream data, originating from the wide camera, can only be sent to the client that initially connected to the robot.

### 1.2.1Heartbeat

The heartbeat command is used to verify the stability of the connection and should be sent at a minimal frequency of 2Hz.

| **Command Code** | **Command Value** | **Command Type** |
|---|---|---|
| 0x21040001 | - | 0 |

> **[Notes]** The minus sign `-` means the command value is meaningless, i.e., the command value will not act on the command.

### 1.2.2Commands for Switching Between Basic States

The switch between robot's basic states is achieved by giving corresponding commands, as shown in the following figure (the corresponding code indicated in parentheses is status value).

![Figure 0](../images/03-motion-host-communication-interface_0.png)

Some of the commands are shown in the table below:

| **Command** | **Code** | **Value** | **Type** | **Function** |
|---|---|---|---|---|
| Stand/Sit | 0x21010202 | - | 0 | Switch between sitting state and standing state |
| STOP | 0x21020C0E | - | 0 | Enables software-based emergency stop |
| Reset to Zero | 0x21010C05 | - | 0 | Initialize the robot's joints |
| Enter AI | 0x21010528 | - | 0 | Enter AI State |
| Exit AI | 0x2101052B | - | 0 | Exit AI State |

### 1.2.3Axis Command

Axis command is the command output from x-axis and y-axis of the two joysticks of the controller, with a value range of: [-32767, 32767]. If the motion host has not received any axis command for more than 250 ms, the command will be considered as invalid by the system and the robot will stop moving.

#### 1.2.3.1 Axis Command in Pose Mode

In pose mode, the client can change the robot's postures by sending axis command to the motion host. If the motion host doesn't receive any axis command for more than one second, the system will consider the command invalid and the robot will return to its normal standing position. If the axis command value is within the dead zone range, it is considered as 0.

| **Command** | **Code** | **Value** | **Dead Zone Range** | **Function** |
|---|---|---|---|---|
| Adjust Roll Angle | 0x21010131 | 0 | [-12553,12553] | Positive value rolls to the right |
| Adjust Pitch Angle | 0x21010130 | 0 | [-6553,6553] | Positive value lowers the head |
| Adjust Body Height | 0x21010102 | 0 | [-20000,20000] | Positive value raises the body |
| Adjust Yaw Angle | 0x21010135 | 0 | [-9553,9553] | Positive value rotates to the right |

#### 1.2.3.2 Axis Command in Move Mode and AI State

In move mode and AI state, the client can change robot's moving direction and speed by sending axis commands to the motion host. The issue frequency of axis command should not be lower than 20Hz. When the axis command value is within the dead zone, it is considered as 0, and the robot stops moving. The positive and negative values of the axis command determine the direction of the speed.

| **Command** | **Code** | **Value** | **Dead Zone Range** | **Function** |
|---|---|---|---|---|
| Translation(Left/Right) | 0x21010131 | 0 | [-12553,12553] | Specifies the expected linear velocity of the robot along the y-axis, with positive value indicating moving to the right. |
| Translation(Forward/Backward) | 0x21010130 | 0 | [-6553,6553] | Specifies the expected linear velocity of the robot along the x-axis, with positive value indicating moving forward. |
| Turning Left/Right | 0x21010135 | 0 | [-9553,9553] | Specifies the expected angular velocity of the robot, with positive value indicating turning to the right. |

#### 1.2.3.3 Stop Command

In move mode, if the axis command is 0, the robot will stop moving.

### 1.2.4Commands for Switching Between Motion Modes

| **Command Name** | **Command Code** | **Command Value** | **Command Type** |
|---|---|---|---|
| Pose Mode | 0x21010D05 | - | 0 |
| Move Mode | 0x21010D06 | - | 0 |

> **[Notes]** This command is invalid when the robot is in AI state.

### 1.2.5 Commands for Switching Between Different Gaits

Robot's gait can be adjusted when it is not in AI state and is in move mode.

| **Command** | **Code** | **Value** | **Type** | **Function** |
|---|---|---|---|---|
| Flat gait in Slow gear | 0x21010300 | - | 0 | Switch the robot from the current gait to a low-speed gait |
| Flat gait in Medium gear | 0x21010307 | - | 0 | Switch the robot from the current gait to a medium-speed gait |
| Flat gait in Fast gear | 0x21010303 | - | 0 | Switch the robot from the current gait to a high-speed gait |
| Flat gait in Crawl gear | 0x21010406 | - | 0 | Switch the robot from the current gait to a low-speed crawling gait, or switch from a low-speed crawling gait to a normal low-speed gait |
| RUG gait in Grip gear | 0x21010402 | - | 0 | Switch the robot from the current gait to a grip gait |
| RUG gait in General gear | 0x21010401 | - | 0 | Switch the robot from the current gait to a general gait |
| RUG gait in H-Step gear | 0x21010407 | - | 0 | Switch the robot from the current gait to a high-lift stepping gait. |

### 1.2.6 Action Commands

When the robot is not in AI state and is in standing or sitting state, action commands can be given to make it perform corresponding action commands.

<table>
<tr><td>**Command**</td><td>**Code**</td><td>**Value**</td><td>**Type**</td><td>**Conditions for executing actions**</td></tr>
<tr><td>Twist</td><td>0x21010204</td><td>-</td><td>0</td><td>In Torque-Control state (standing state)</td></tr>
<tr><td>Turn over</td><td>0x21010205</td><td>-</td><td>0</td><td>In sitting state</td></tr>
<tr><td>Moonwalk</td><td>0x2101030C</td><td>-</td><td>0</td><td>In Torque-Control state (standing state)</td></tr>
<tr><td>Backflip</td><td>0x21010502</td><td>-</td><td>0</td><td>In sitting state</td></tr>
<tr><td>Hello</td><td>0x21010507</td><td>-</td><td>0</td><td>In sitting state</td></tr>
<tr><td>Long Jump</td><td>0x2101050B</td><td>-</td><td>0</td><td>In sitting state</td></tr>
<tr><td>Twist Jump</td><td>0x2101020D</td><td>-</td><td>0</td><td>In Torque-Control state (standing state)</td></tr>
<tr><td rowspan="2">Stop Action</td><td rowspan="2">0x21010C0B</td><td>0</td><td rowspan="2">-</td><td rowspan="2">In performing continuous actions such as Twist and Moonwalk</td></tr>
<tr><td>1</td></tr>
</table>

> **[Notes]** When sending the **Stop Action** command (0x21010C0B), command value **0** and **1** must be sent simultaneously to ensure that the robot can correctly execute the stop action command.

### 1.2.7 Commands for Switching Between Control Modes

The control mode determines the source of speed commands that the robot responds to. In navigation mode, the robot responds to speed commands issued by the perception host, while in manual mode, the robot responds to speed commands issued by the controller.

| **Command** | **Code** | **Value** | **Type** | **Function** |
|---|---|---|---|---|
| Navigation | 0x21010C03 | - | 0 | Switch the robot from manual mode to navigation mode |
| Manual | 0x21010C02 | - | 0 | Switch the robot from navigation mode to manual mode |

> **[Notes]** When the robot is in AI state, switching to navigation mode is not supported.

### 1.2.8 Commands for Saving Data

In the event of a malfunction, data saving function allows the robot to save data from the previous 100 seconds, and then the robot will will have a soft emergency stop and quit the motion program.

| **Command Code** | **Command Value** | **Command Type** |
|---|---|---|
| 0x21010C01 | - | 0 |

### 1.2.9 Commands for Keep Stepping Mode

When keep stepping mode is enabled, the robot will keep stepping even if no axis commands are received when the robot is not in AI state.

| **Command Code** | **Command Value** | **Command Type** |
|---|---|---|
| 0x21010C06 | 1 = Enable, 2 = Disable | 0 |

### 1.2.10 Voice Commands and Speaker Commands

The App recognizes user voice and sends voice commands with corresponding command values to control robot movement.

| **Command Code** | **Command Value** | **Command Type** |
|---|---|---|
| 0x21010C0A | See the table below | 0 |

The command functions corresponding to the values of the voice commands are shown in the table below:

| **Value** | **Meaning** |
|---|---|
| 0 | Stop voice command |
| 1 | Stand up |
| 2 | Sit down |
| 3 | Move forward |
| 4 | Move backward |
| 5 | Translate to the left |
| 6 | Translate to the right |
| 7 | Stop |
| 8 | Head down |
| 9 | Head up |
| 11 | Look left |
| 12 | Look right |
| 13 | Turn left by 90° |
| 14 | Turn right by 90° |
| 15 | Turn back by 180° |
| 22 | Greeting(perform the action Hello) |

Speaker Command:

| **Command Name** | **Command Code** | **Command Value** | **Command Type** |
|---|---|---|---|
| Speaker Command | 0x2101030D | 0 = Turn off the speaker<br>1 = Turn on the speaker<br>2 = Check speaker status | 0 |

If the speaker command value is set to 2, which means checking the speaker status, the motion host will report the speaker status:

| **Command Code** | **Command Type** | **Content** |
|---|---|---|
| 0x11050f08 | 0 | 0 = The speaker is off<br>1 = The speaker is on |

> **[Notes]** After receiving a voice command, the robot will repeatedly execute the corresponding action in a loop until it receives the command (0x21010C0A, 0, 0), at which point the action will stop.

### 1.2.11 Commands for Perception Settings

Developers can send the following commands to the motion host to enable or disable related functions.

| **Command Name** | **Command Code** | **Command Value** | **Command Type** |
|---|---|---|---|
| Turn off all AI options | 0x21012109 | 0x00 | 0 |
| Enable auto stop function | 0x21012109 | 0x20 | 0 |
| Enable tracking function | 0x21012109 | 0xC0 | 0 |

In addition, developers can send the following commands to the perception host, with the target IP and port as `192.168.1.103:43899`.

| **Command Name** | **Command Code** | **Command Value** | **Command Type** |
|---|---|---|---|
| Enable obstacle avoidance function | 0x21012109 | 0x40 | 0 |

If the IP of motion host is `192.168.1.120`, the address for streaming the video from robot's wide-angle camera is: `rtsp://192.168.1.120:8554/test`. If the IP of motion host is `192.168.2.1`, the address for streaming the video from robot's wide-angle camera is: `rtsp://192.168.2.1:8554/test`.

> **[Notes]** When using the functions described in this section, ensure that the robot is not in AI state.

### 1.2.12 Speed Commands

The speed commands are complex commands, and the data values each speed command carries are all double-precision floating-point type, which need to be sent to the robot when it is in navigation mode.

| **Command Name** | **Command Code** | **Command Type** | **Value Range** |
|---|---|---|---|
| Angular velocity (rad/s) | 0x0141 | 1 | [-1.5,1.5] |
| Linear velocity in robot x-axis (m/s) | 0x0140 | 1 | [-1.0,1.0] |
| Linear velocity in robot y-axis (m/s) | 0x0145 | 1 | [-0.5,0.5] |

### 1.2.13 Commands for Switching AI Gaits

Robot's AI gait can be adjusted when it is in AI state.

| **Command** | **Code** | **Value** | **Type** | **Function** |
|---|---|---|---|---|
| Basic | 0x2101052A | - | 0 | Switch the robot from the current gait to the AI basic gait. |
| Fast | 0x2101052E | - | 0 | Switch the robot from the current gait to the AI fast gait. |
| Jump | 0x21010529 | - | 0 | Switch the robot from the current gait to the AI jump gait |
| Stand | 0x2101052C | - | 0 | Switch the robot from the current gait to the AI stand gait |

> **[Notes]** AI Jump and AI Stand gaits are intended for posture adjustment only. Do not control the robot’s movement while it is in these gaits.

### 1.2.14 AI Action Commands

Robot's AI gait can be adjusted when it is in AI state.

<table>
<tr><td>**Command**</td><td>**Code**</td><td>**Value**</td><td>**Type**</td><td>**Function**</td><td>**Conditions of Use**</td></tr>
<tr><td rowspan="4">AI action</td><td rowspan="4">0x2101030E</td><td>4</td><td>0</td><td>Performing handstand action</td><td>In AI Stand gait</td></tr>
<tr><td>64</td><td>0</td><td>Performing backflip action</td><td>In AI Jump gait</td></tr>
<tr><td>128</td><td>0</td><td>Performing leap action</td><td>In AI Jump gait</td></tr>
<tr><td>0</td><td>0</td><td>Stop performing the AI action</td><td>When performing jump action</td></tr>
</table>

> **[Notes]** Handstand is a time-limited action with a maximum duration of 10 seconds per execution. After the performance ends, the robot will automatically return to the quadruped standing posture.

## 1.3Command Set for Information Reception

Users can obtain the information reported by the motion host according to the following command format.

### 1.3.1Robot State

| **Command Code** | **Command Type** | **Content** | **Frequency** |
|---|---|---|---|
| 0x0901 | 1 | `RobotStateUpload` structure (details below) | 50 Hz |

```cpp
struct RobotStateUpload{
  int robot_basic_state;
  int robot_gait_state;
  int robot_policy_state;
  double rpy[3];
  double rpy_vel[3];
  double xyz_acc[3];
  double pos_world[3];
  double vel_world[3];
  double vel_body[3];
  unsigned touch_down_and_stair_trot;
  bool is_charging;
  unsigned error_state;
  int robot_motion_state;
  double battery_level;
  int task_state;
  bool is_robot_need_move;
  bool zero_position_flag;
  bool is_after_first_start;
  bool is_voice_ctrl_enable;
  double ultrasound[2];
};
```

| **Field** | **Type** | **Meaning** |
|---|---|---|
| robot_basic_state | int | Robot's current basic state |
| robot_gait_state | int | Robot's current gait |
| robot_policy_state | int | Robot's current AI gait |
| rpy[3] | double | IMU angle |
| rpy_vel[3] | double | IMU angular velocity |
| xyz_acc[3] | double | IMU acceleration |
| pos_world[3] | double | Robot's posture in world coordinate system |
| vel_world[3] | double | Robot's velocity in world coordinate system |
| vel_body[3] | double | Robot velocity in body coordinate system |
| touch_down_and_stair_trot | unsigned | Invalid data, used as a placeholder only |
| is_charging | bool | Invalid data, used as a placeholder only |
| error_state | unsigned | Invalid data, used as a placeholder only |
| robot_motion_state | int | Robot's motion state |
| battery_level | double | Battery power percentage in decimal form |
| task_state | int | Invalid data, used as a placeholder only |
| is_robot_need_move | bool | Balance state when the robot is subjected to external force |
| zero_position_flag | bool | Flag indicating the state of Reset-to-Zero |
| is_after_first_start | bool | First-time start flag |
| is_voice_ctrl_enable | bool | Voice control function flag |
| ultrasound[2] | double | Ultrasonic data |

The values in the field `robot_basic_state` correspond to the following robot basic states:

| **Variable Value** | **Robot's basic state** |
|---|---|
| 1 | Sitting State |
| 4 | Prepare State |
| 5 | Sit-to-Stand State |
| 6 | Torque-control State |
| 7 | Stand-to-Sit State |
| 8 | Lose Control Protection State |
| 9 | Posture Adjustment State |
| 11 | Flipping over State |
| 16 | AI State |
| 17 | Reset-to-Zero State |
| 18 | Backflip State(be performing Backflip action) |
| 20 | Hello State(be performing Hello action) |

> **[Notes]** The transition relations for basic states can be referred to in 1.2.2.

The values of the field `robot_gait_state` correspond to the following robot gaits:

| **Variable Value** | **Gait** |
|---|---|
| 0 | Flat gait in Slow gear |
| 2 | RUG gait in General gear |
| 4 | Flat gait in Medium gear |
| 5 | Flat gait in Fast gear |
| 6 | RUG gait in Grip gear |
| 13 | RUG gait in H-Step gear |
| 12 | Moonwalk |

The values of the field `robot_policy_stat` correspond to the following robot AI gaits:

| **Variable Value** | **AI Gait** |
|---|---|
| 0 | AI Basic |
| 16 | AI Jump |
| 18 | AI Stand |
| 20 | AI Fast |

The field `rpy[3]` may contain the following information:

```cpp
double rpy[3] = {roll,pitch,yaw};
```

| **Element** | **Meaning** |
|---|---|
| roll | Roll angle (°) of IMU in world coordinate system |
| pitch | Pitch angle (°) of IMU in world coordinate system |
| yaw | Yaw angle (°) of IMU in world coordinate system |

The field `rpy_vel[3]` may contain the following information:

```cpp
double rpy_vel[3] = {roll_vel,pitch_vel,yaw_vel};
```

| **Element** | **Meaning** |
|---|---|
| roll_vel | Roll angular velocity (rad/s) of IMU in world coordinate system |
| pitch_vel | Pitch angular velocity (rad/s) of IMU in world coordinate system |
| yaw_vel | Yaw angular velocity (rad/s) of IMU in world coordinate system |

The field `xyz_acc[3]` may contain the following information:

```cpp
double xyz_acc[3] = { x_acc,y_acc,z_acc };
```

| **Element** | **Meaning** |
|---|---|
| x_acc | Acceleration (m/s²) of IMU on x-axis in world coordinate system |
| y_acc | Acceleration (m/s²) of IMU on y-axis in world coordinate system |
| z_acc | Acceleration (m/s²) of IMU on z-axis in world coordinate system |

The field `pos_world[3]` may contain the following information:

```cpp
double pos_world[3] = {x,y,yaw};
```

| **Element** | **Meaning** |
|---|---|
| x | X-coordinate value (m) of the robot in world coordinate system |
| y | Y-coordinate value (m) of the robot in world coordinate system |
| yaw | Yaw angle (rad) of the robot in world coordinate system |

The field `vel_world[3]` may contain the following information:

```cpp
double vel_world[3] = {x_vel,y_vel,yaw_vel};
```

| **Element** | **Meaning** |
|---|---|
| x_vel | Linear velocity (m/s) on the x-axis of the world coordinate system |
| y_vel | Linear velocity (m/s) on the y-axis of the world coordinate system |
| yaw_vel | Yaw angular velocity (rad/s) in the world coordinate system |

The field `vel_body[3]` may contain the following information:

```cpp
double vel_body[3] = {x_vel,y_vel,yaw_vel};
```

| **Element** | **Meaning** |
|---|---|
| x_vel | Linear velocity (m/s) on the x-axis of the body coordinate system |
| y_vel | Linear velocity (m/s) on the y-axis of the body coordinate system |
| yaw_vel | Yaw angular velocity (rad/s) in the body coordinate system |

The meanings of the values in the field `robot_motion_state` are as follows:

| **Variable Value** | **Robot's motion state** |
|---|---|
| 0 | In the state corresponding to the value of `robot_basic_state` |
| 1 | Stepping with the gait corresponding to the value of `robot_gait_state`/Stepping with the AI gait corresponding to the value of `robot_policy_state` |
| 2 | The robot is performing Twist |
| 4 | The robot is performing Twist Jump |
| 11 | The robot is performing Long Jump |

> **[Notes]** The robot's basic status `robot_basic_state`, gait state `robot_gait_state`/AI gait state `robot_policy_state`, and motion state `robot_motion_state` together define the robot's status. Please refer to Appendix 2.2 for details.

The values in the field `is_robot_need_move` have the following meanings:

| **Variable Value** | **Balanced state** |
|---|---|
| 0 | Able to maintain balance |
| 1 | Unable to maintain balance, and needs to step to adjust its posture |

The values in the field `zero_position_flag` have the following meanings:

| **Variable Value** | **Zero position** |
|---|---|
| 0 | Reset-to-Zero uncompleted or exited |
| 1 | Reset-to-Zero completed |

The values in the field `is_after_first_start` have the following meanings:

| **Variable Value** | **Status** |
|---|---|
| 0 | Not first start |
| 1 | First start |

The values in the field `is_voice_control_enable` have the following meanings:

| **Variable Value** | **Voice control function state** |
|---|---|
| 0 | Off |
| 1 | On |

The field `ultrasound[2]` may contain the following information:

```cpp
double ultrasound[2] = {forward_distance,backward_distance};
```

| **Element** | **Meaning** |
|---|---|
| forward_distance | Distance between the robot and the front obstacle (m) |
| backward_distance | Distance between the robot and the rear obstacle (m) |

> **[Notes]** The valid range of ultrasound is [0.28m, 4.50m]. When the distance to the obstacle is less than 0.28m, it is displayed as 0.28m. When the distance to the obstacle is greater than 4.50m, it is displayed as 4.50m.

### 1.3.2Joint Information

Information of robot joints includes angles, angular velocities and other information. The command codes are as follows:

| **Command** | **Code** | **Type** | **Content** | **Frequency** |
|---|---|---|---|---|
| Angle | 0x0902 | 1 | `RobotJointAngle` structure (details below) | 100 Hz |
| Angle velocity | 0x0903 | 1 | `RobotJointVel` structure (details below) | 100 Hz |

```cpp
/// Robot's joint angle 0x0902
struct RobotJointAngle{
double joint_angle[12]; /// Unit:rad
};
/// Robot's joint angular velocity 0x0903
struct RobotJointVel{
double joint_vel[12]; /// Unit:rad/s
};
```

Each leg of Jueying Lite3 consists of 3 joints: HipX (the hip joint for abduction and adduction), HipY (the hip joint for flexion and extension), and Knee.

The order of the 12 joints is FL_HipX, FL_HipY, FL_Knee, FR_HipX, FR_HipY, FR_Knee, HL_HipX, HL_HipY, HL_Knee, HR_HipX, HR_HipY, HR_Knee (F, H, L and R means front, hind, left and right respectively).

---

# 2Appendix

## 2.1UDP Message Parsing

In this section, the joint angle data uploaded by the robot is analyzed as an example.

```cpp
/* Raw data, total length of 108 bytes
 * 0209 0000 6000 0000 0100 0000 2efd 3ccf
 * 47e4 e1bf f130 4992 f49e e7bf c3d7 eefe
 * 8567 f13f 9ae4 b66d 6583 f1bf 24d8 f33c
 * 3d00 f13f 8c16 222a 0b1f 0140 e8ba aaaa
 * 3803 ef3f d009 0000 60bd d2bf db04 3353
 * 1150 e73f 7d0b 0000 72f0 e53f 0a3d 0cc3
 * f071 e73f c3d7 eefe 7b52 f93f
*/
/**********************************************************************************/
///Content analysis
// 0209 0000 	// xxxx command code is 0x0902
// 6000 0000 	// yyyy data length of the main text is 0x60, which is 96 bytes in length
// 0100 0000 	// zzzz is 1, indicating it is a complex command followed by main text
/*
 * bbbbbbbbbb...................
 * The following is the main text, with a total of 96 bytes; the data is an array of double type with a length of 12
 * 2efd 3ccf 47e4 e1bf f130 4992 f49e e7bf
 * c3d7 eefe 8567 f13f 9ae4 b66d 6583 f1bf
 * 24d8 f33c 3d00 f13f 8c16 222a 0b1f 0140
 * e8ba aaaa 3803 ef3f d009 0000 60bd d2bf
 * db04 3353 1150 e73f 7d0b 0000 72f0 e53f
 * 0a3d 0cc3 f071 e73f c3d7 eefe 7b52 f93f
*/
// Corresponding to robot joint angles
double joint_angle[12] = {-0.5591162726995316, -0.7381537301203293, 1.0877742727584383,
-1.0945791516990426, 1.0625584011991203, 2.1401580135014395,
0.9691432317102597, -0.2928085327149832, 0.7285238862024487,
0.6856012344363617, 0.7326587495353192, 1.5826377828902742};
```

## 2.2Lookup Table for Robot Status

The values of (robot_basic_state, robot_gait_state/robot_policy_state, robot_motion_state) correspond to the following states in the table:

| **Value** | **State** |
|---|---|
| (1,0,0) | Sitting State |
| (1,0,11) | The robot is performing Long Jump |
| (4,0,0) | Prepare State |
| (5,0,0) | Sit-to-Stand State |
| (6,0,0) | In Torque-control state (standing) with Flat gait in Slow gear |
| (6,0,1) | Stepping with Flat gait in Slow gear or twisting the body according to axis command |
| (6,0,2) | The robot is performing Twist |
| (6,0,4) | The robot is performing Twist Jump |
| (6,2,0) | In Torque-control state (standing) with RUG gait in General gear |
| (6,2,1) | Stepping with RUG gait in General gear |
| (6,4,0) | In Torque-control state (standing) with Flat gait in Medium gear |
| (6,4,1) | Stepping with Flat gait in Medium gear |
| (6,5,0) | In Torque-control state (standing) with Flat gait in Fast gear |
| (6,5,1) | Stepping with Flat gait in Fast gear |
| (6,6,0) | In Torque-control state (standing) with RUG gait in Grip gear |
| (6,6,1) | Stepping with RUG gait in Grip gear |
| (6,12,1) | The robot is performing Moonwalk |
| (6,13,0) | In Torque-control state (standing) with RUG gait in H-Step gear |
| (6,13,1) | Stepping with RUG gait in H-Step gear |
| (7,0,0) | Sitting State |
| (8,0,0) | Lose Control Protection State |
| (9,0,0) | Posture Adjustment State |
| (11,0,0) | Flipping over state |
| (16,0,1) | In AI state and in the AI base gait |
| (16,16,1) | In AI state and in the AI jump gait |
| (16,18,1) | In AI state and in the AI stand gait |
| (16,20,1) | In AI state and in the AI fast gait |
| (17,0,0) | Reset-to-Zero State |
| (18,0,0) | Backflip State(be performing Backflip action) |
| (20,0,0) | Hello State(be performing Hello action) |
