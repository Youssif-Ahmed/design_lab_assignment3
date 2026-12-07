# ROS 2 Assignment: Robotic Arm — URDF, Simulation, Hardware Control and Pick-and-Place
 
**Course:** Robotics, Advanced ROS 2
**ROS 2 distribution:** Jazzy (Ubuntu 24.04) with Gazebo (`gz sim`)
 
A complete ROS 2 project that models a 4-joint robotic arm in URDF, visualizes it in RViz2, simulates it in Gazebo with `ros2_control`, drives it with `trajectory_msgs/JointTrajectory` messages, and bridges slider commands to real servo motors through an Arduino. **Lab 3** adds a gripper, forward/inverse kinematics and a `PickAndPlace` **action server**.
 
## Team
 
| Name | ID |
|------|----|
| Youssif Ahmed | 9522 |
| Yahia Haythem | 9613 |
| Adham Ramadan | 9598 |
 
## Repository contents
```
design_lab_assignment3/
├── README.md
├── .gitignore             
├── firmware/
│   └── arm_servo/
│       └── arm_servo.ino            # Arduino sketch (4 servos)
├── arm_interfaces/              # Lab 3 action definition (ament_cmake)
│   ├── action/PickAndPlace.action
│   ├── CMakeLists.txt
│   └── package.xml
├── arm_description/             # Robot model and RViz2 (ament_cmake)
│   ├── launch/display.launch.py
│   ├── rviz/arm.rviz
│   ├── urdf/
│   │   ├── arm.urdf.xacro       # Lab 2 arm
│   │   └── arm_lab3.urdf.xacro  # Lab 3 arm + gripper
│   ├── CMakeLists.txt
│   └── package.xml
├── arm_bringup/                 # Gazebo bringup (ament_cmake)
│   ├── config/
│   │   ├── controllers.yaml
│   │   └── controllers_lab3.yaml
│   ├── launch/
│   │   ├── sim.launch.py
│   │   ├── hardware.launch.py
│   │   └── pick_and_place.launch.py
│   ├── worlds/arm_world.sdf
│   ├── CMakeLists.txt
│   └── package.xml
└── arm_control/                 # Python nodes (ament_python)
    ├── arm_control/
    │   ├── __init__.py
    │   ├── trajectory_publisher.py
    │   ├── slider_gui.py
    │   ├── hardware_bridge.py
    │   ├── kinematics.py
    │   └── pick_and_place_server.py
    ├── test/
    │   ├── test_kinematics.py
    │   └── test_bridge_protocol.py
    ├── resource/arm_control
    ├── package.xml
    ├── setup.cfg
    └── setup.py
```
 
This repository contains only source packages (no `build/`, `install/` or `log/` folders).
 
---
 
## The arm
 
Dimensions come from Figure 1 of the assignment (Lab 2) and from the Lab 3 sheet. Each link is modelled as a cylinder (the Lab 3 gripper uses boxes).
 
| Link | Lab 2 | Lab 3 | Description |
|------|-------|-------|-------------|
| `base_link` | 8 cm | 7.1 cm | Base, fixed to `world` |
| `link1` | 12 cm | 10 cm | Shoulder link |
| `link2` | 15 cm | 12.8 cm | Upper arm |
| `link3` | 9 cm | 7 cm | Forearm |
| `end_effector` | 6 cm | 11 cm (wrist to gripper tip) | Lab 2: end-effector cylinder. Lab 3: gripper palm + fixed jaw + moving jaw + `ee_tip` frame |
 
**Kinematic chain:**
`world → base_link → joint1 → link1 → joint2 → link2 → joint3 → link3 → joint4 → end_effector`
(Lab 3 adds `gripper_joint` → `gripper_jaw` and fixed `gripper_fixed_jaw`, `ee_tip`.)
 
| Joint | Type | Parent → Child | Axis | Limits (rad) |
|-------|------|----------------|------|--------------|
| `joint1` | revolute | `base_link` → `link1` | z (base yaw) | `-1.5708` to `1.5708` |
| `joint2` | revolute | `link1` → `link2` | y | `-1.5708` to `1.5708` |
| `joint3` | revolute | `link2` → `link3` | y | `-1.5708` to `1.5708` |
| `joint4` | revolute | `link3` → `end_effector` | y (wrist) | `-1.5708` to `1.5708` |
| `gripper_joint` (Lab 3) | revolute | `end_effector` → `gripper_jaw` | y | `0.0` (closed) to `0.8` |
 
Zero pose = every link straight up. Every link has `<visual>`, `<collision>` and `<inertial>` tags.
 
## Package descriptions
 
| Package | Node / File | Description |
|---------|-------------|-------------|
| `arm_description` | `arm_lab3.urdf.xacro` | Lab 3 model: new dimensions, gripper, `ee_tip` frame. |
| `arm_description` | `display.launch.py` | Starts `robot_state_publisher`, `joint_state_publisher_gui` and RViz2 (RobotModel display, fixed frame `base_link`). No Gazebo. |
| `arm_bringup` | `pick_and_place.launch.py` |Gazebo + robot_state_publisher + ros2_control (joint_state_broadcaster, arm_controller, gripper_controller) + RViz2 + PickAndPlace action server.|
| `arm_control` | `slider_gui.py` | Tkinter GUI, one slider per joint. Publishes to `/arm_controller/joint_trajectory` **and** to `/arduinodegrees`. |
| `arm_control` | `hardware_bridge.py` | Subscribes to `/arduinodegrees`, clamps to 0–180, sends `a1,a2,a3,a4` to the Arduino over serial. |
| `arm_control` | `kinematics.py` | Lab 3: forward kinematics (DH matrices) and geometric inverse kinematics. No ROS imports. |
| `arm_control` | `pick_and_place_server.py` | Lab 3: action server `/pick_and_place`. |
| `arm_interfaces` | `PickAndPlace.action` | Lab 3: goal `pick_pose`/`drop_pose`, result `success`, feedback `distance` (mm) + `status` (0–3). |
 
---
 
## Dependencies
 
```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-rviz2 ros-jazzy-robot-state-publisher python3-numpy python3-serial python3-tk
```
 
Firmware: Arduino IDE (or PlatformIO) with the `Servo` library (bundled with the Arduino IDE).
 
## Build
 
```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/Youssif-Ahmed/design_lab_assignment3.git .
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```
 
> **Note:** Every new terminal session requires `source ~/ros2_arm_assignment/install/setup.bash` before running any ROS 2 command for these packages.
 
> **Note:** Run the static check first if a build or launch fails: `python3 tools/check_tree.py`. It tells you if a file referenced by `setup.py` or a launch file is missing.
 
---
 
## How to run each part
 
### Part 1: URDF in RViz2
Shows the robot model with `robot_state_publisher` and a joint slider window:
```bash
ros2 launch arm_description display.launch.py
```
 
### Part 2: Gazebo + RViz2 simulation
Gazebo + robot_state_publisher + ros2_control (joint_state_broadcaster, arm_controller gripper_controller) + RViz2 + PickAndPlace action server.
```bash
ros2 launch arm_bringup pick_and_place.launch
```
 
### Part 3: Hardware bridge
Connect the Arduino, upload the firmware, **close the Arduino Serial Monitor**, then run (in a third terminal, next to Parts 2 and 4):
```bash
ros2 run arm_control hardware_bridge
```

# Terminal 1 
```
ros2 launch arm_bringup pick_and_place.launch.py
```
 
# Terminal 2 (To test the action sever)
```
ros2 action send_goal /pick_and_place arm_interfaces/action/PickAndPlace \
  "{pick_pose: {position: {x: 0.1, y: 0.0, z: 0.2}, orientation: {w: 1.0}}, \
    drop_pose: {position: {x: 0.2, y: 0.1, z: 0.05}, orientation: {w: 1.0}}}" --feedback

```
An unreachable target (e.g. `x: 1.0`) aborts the goal with `success: false` before the arm moves.
 
# Terminal 3  
```
ros2 run arm_control hardware_bridge
```

---
 
## Commands to try every requirement
 
Open a separate terminal, source your workspace, and use the commands below.
 
### 1. Check the URDF
```bash
check_urdf <(xacro ~/ros2_arm_assignment/src/arm_description/urdf/arm.urdf.xacro)
ros2 run tf2_tools view_frames
```
 
### 2. Send a manual trajectory
Commands the 4 joints to 1.0 rad within 2 seconds (needs Part 2 running). Joint limits are ±1.5708 rad:
```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: ['joint1','joint2','joint3','joint4'], points: [{positions: [1.0, 1.0, 1.0, 1.0], time_from_start: {sec: 2, nanosec: 0}}]}"
```
> This moves Gazebo and RViz2 only. The hardware follows `/arduinodegrees`, which only `slider_gui` publishes (see **Hardware**).
 
### 3. Verify joint states
```bash
ros2 topic echo /joint_states
```
 
### 4. Check the angles sent to the Arduino
```bash
ros2 topic echo /arduinodegrees
```
Example with all sliders at 0: `data: 90,90,90,90`.
 
### 5. Check the topic graph
```bash
ros2 topic list
ros2 topic info /arm_controller/joint_trajectory
rqt_graph
```
 
### 6. Check the controllers
```bash
ros2 control list_controllers
```
Expected: `joint_state_broadcaster` and `arm_controller` (plus `gripper_controller` in Lab 3), all `active`.
 
---
 
## Hardware
 
### Architecture
 
```
slider_gui ──► /arduinodegrees ──► hardware_bridge ──(USB serial)──► Arduino ──(PWM)──► Servo motors
```
 
1. `slider_gui` converts each slider value from radians to servo degrees (`deg = degrees(rad) + 90`, so 0 rad = servo centre 90°) and publishes them as a `std_msgs/String`, e.g. `"90,135,45,90"`.
2. `hardware_bridge` parses the string, rejects anything that is not exactly 4 numbers, clamps each value to 0–180 and writes `S,<a1>,<a2>,<a3>,<a4>\n`.
3. The firmware ignores any line that does not start with `S,`, clamps again and drives the servos with `Servo.write()`.
 
### Transport and message format
 
| Item | Choice |
|------|--------|
| Transport | USB serial (`pyserial`), 115200 baud |
| ROS topic into the bridge | `/arduinodegrees`, `std_msgs/String`, `"a1,a2,a3,a4"` |
| Serial message format | Plain text, one line per command, newline terminated |
| Format | `S,<a1>,<a2>,<a3>,<a4>\n` (integer degrees, 0–180) |
| Example | `S,90,45,120,90\n` |
| Angle conversion | `deg = clamp(degrees(rad) + 90, 0, 180)` |
| Parameters of `hardware_bridge` | `port` (default `/dev/ttyACM0`), `baud` (default `115200`) |
 
### Joint to servo mapping
 
| ROS joint | Servo | Arduino pin | Role |
|-----------|-------|-------------|------|
| `joint1` | Servo 1 | D3 | Base rotation |
| `joint2` | Servo 2 | D5 | Arm joint |
| `joint3` | Servo 3 | D6 | Arm joint |
| `joint4` | Servo 4 | D9 | Wrist (optional) |
 
### Wiring (Arduino Uno / Nano)
 
| Board pin | Connects to |
|-----------|-------------|
| D3 (PWM) | Servo 1 signal wire (base rotation) |
| D5 (PWM) | Servo 2 signal wire |
| D6 (PWM) | Servo 3 signal wire |
| D9 (PWM) | Servo 4 signal wire |
| External 5–6 V supply (+) | Servo power (red wires) |
| GND | Servo ground (brown/black wires), **shared with the external supply ground** |
 
> Power the servos from an external supply, not from the board, and share a common ground with the board. Update the pins in `arm_servo.ino` to match your board.
 
### Uploading the firmware
 
1. Open `firmware/arm_servo/arm_servo.ino` in the Arduino IDE.
2. Select your board and port.
3. Upload.
4. Close the Serial Monitor before starting `hardware_bridge`, since it needs the port.
 
### Known limitation
 
`hardware_bridge` listens to `/arduinodegrees`, **not** to `/arm_controller/joint_trajectory`. So the real servos follow the **slider GUI** only; `trajectory_publisher` and `ros2 topic pub` move Gazebo/RViz2 but not the hardware.
 
---

### State machine
 
| status | phase | action |
|--------|-------|--------|
| 0 | moving to object | IK(pick) → `/arm_controller/joint_trajectory`, wait until FK distance ≤ 10 mm |
| 1 | gripping | close gripper (`/gripper_controller/joint_trajectory`) |
| 2 | moving object | IK(drop) → trajectory, wait until FK distance ≤ 10 mm |
| 3 | dropping | open gripper → `success: true` |
 
### DH table (standard DH, H = 0.071 + 0.10 = 0.171 m)
 
| i | theta | d | a | alpha |
|---|-------|---|---|-------|
| 1 | q1 | H | 0 | -90° |
| 2 | q2 − 90° | 0 | L2 = 0.128 | 0 |
| 3 | q3 | 0 | L3 = 0.07 | 0 |
| 4 | q4 | 0 | 0 | 0 |
| E | 0 | 0 | 0.11 | 0 |
 
`T = T01 · T12 · T23 · T34 · T4E`. Zero pose = arm straight up (tip at z = 0.479 m).
 
### Inverse kinematics (geometric)
 
1. `q1 = atan2(y, x)` (or +180° and reach backwards if the yaw limit is exceeded).
2. Gripper angle from vertical `phi = q2 + q3 + q4`, tried from pointing down (180°) outwards in 1° steps.
3. Wrist point: `u = r − 0.11 sin(phi)`, `v = z − H − 0.11 cos(phi)`.
4. `D = (u² + v² − L2² − L3²) / (2 L2 L3)`, `q3 = ±acos(D)` (elbow up first).
5. `q2 = atan2(u, v) − atan2(L3 sin q3, L2 + L3 cos q3)`, `q4 = phi − q2 − q3`.
6. Keep solutions inside ±90° and above the floor; pick the one closest to the current joints.
 
### Server parameters
 
`arrival_tolerance_mm` 10, `move_timeout` 20 s, `joint_speed` 0.8 rad/s, `min_move_time` 1.5 s, `gripper_open` 0.6 rad, `gripper_closed` 0.0, `gripper_move_time` 1 s, `gripper_tolerance` 0.05 rad, `gripper_timeout` 4 s, `feedback_rate` 10 Hz.
 
---
 

