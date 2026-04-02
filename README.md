# Bimanual OpenArm Control System

ROS 2 control package for the **OpenArm v10 bimanual** robot. Provides a "preview in RViz, then execute on real robot" workflow using slider GUI + a terminal-based `capture_and_execute` tool.

**Hardware:** Two OpenArm v10 7-DOF arms + grippers, connected via CAN (can0 = right arm, can1 = left arm).

---

## Table of Contents

1. [Prerequisites](#prerequisites)
2. [One-Time Setup](#one-time-setup)
3. [After Every Reboot — Step by Step](#after-every-reboot--step-by-step)
4. [How It Works](#how-it-works)
5. [Simulation Mode (No Hardware)](#simulation-mode-no-hardware)
6. [Troubleshooting](#troubleshooting)
7. [Known Issues](#known-issues)
8. [Package Structure](#package-structure)

---

## Prerequisites

- Ubuntu 22.04, ROS 2 Humble
- `ros2controlcli` installed (`sudo apt install ros-humble-ros2controlcli`) — provides the `ros2 control` command
- `openarm_ros2` packages installed in `~/ros2_ws/` (provides `openarm_description`, `openarm_bringup`, `openarm_can`)
- CAN USB adapters connected (two interfaces: `can0` for right arm, `can1` for left arm)
- Your `~/.bashrc` already contains (verified):
  ```bash
  source /opt/ros/humble/setup.bash
  source /home/weibo/ros2_ws/install/setup.bash
  ```
  This means every new terminal automatically has ROS 2 and the workspace ready.

---

## One-Time Setup

Only do this once (or after modifying the source code).

### 1. Copy source to workspace

```bash
mkdir -p ~/ros2_ws/src
cp -r "/home/weibo/Downloads/Weibo_openarm control/ros2_control" ~/ros2_ws/src/bimanual_control
```

### 2. Build

```bash
cd ~/ros2_ws
colcon build --packages-select bimanual_control
```

### 3. Verify

```bash
source ~/ros2_ws/install/setup.bash
ros2 pkg list | grep bimanual_control
# Should print: bimanual_control
```

---

## After Every Reboot — Step by Step

Follow these steps in order every time you power on the machine.

### Step 1: Set up CAN interfaces

The CAN interfaces reset after every reboot. Open a terminal and run:

```bash
openarm-can-configure-socketcan can0 -fd -b 1000000 -d 5000000
openarm-can-configure-socketcan can1 -fd -b 1000000 -d 5000000
```

> This uses the OpenArm tool (defaults: 1 Mbps bitrate, 5 Mbps data rate).
> If the tool is not on PATH, try: `source ~/ros2_ws/install/setup.bash` first.

Verify they are up:

```bash
ip link show can0
ip link show can1
# Both should show "state UP"
```

Verify the CAN and Calibrate the robot:

```bash
openarm-can-zero-position-calibration
# You should see the robot's right arm start to move to execute the self-calibration"
```

### Step 2: Rebuild (if you changed code)

Only needed if you edited any source files since the last build.

```bash
cd ~/ros2_ws

# Re-copy source and rebuild bimanual_control
rm -rf src/bimanual_control build/bimanual_control install/bimanual_control
cp -r "/home/weibo/Downloads/Weibo_openarm control/ros2_control" ~/ros2_ws/src/bimanual_control
colcon build --packages-select bimanual_control

# If you also changed openarm_description (e.g. URDF/xacro), rebuild it too:
# colcon build --packages-select openarm_description
```

### Step 3: Start the hardware (Terminal 1)

Open a **new terminal**. This launches the OpenArm hardware drivers, `ros2_control`, joint state broadcaster, trajectory controllers, and RViz.

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py
```

Wait until you see the robot appear in RViz and the controllers are loaded. You can verify controllers are active:

```bash
# In a spare terminal:
ros2 control list_controllers
```

You should see:
- `joint_state_broadcaster` — active
- `left_joint_trajectory_controller` — active
- `right_joint_trajectory_controller` — active
- `left_gripper_controller` — active
- `right_gripper_controller` — active

### Step 4: Start the preview slider + ghost robot (Terminal 2)

Open a **new terminal**. This launches the slider GUI, a preview robot_state_publisher for the ghost robot, and a static TF bridge.

```bash
ros2 launch bimanual_control bimanual_control.launch.py mode:=real
```

After this starts:
- A **slider GUI window** appears — drag sliders to pose the robot
- In RViz you should see a **semi-transparent (ghost) robot** that moves with the sliders
- The **solid robot** in RViz shows the real hardware position

> **Note:** This does NOT open a second RViz window. The bringup in Terminal 1 already started RViz. If you want to skip the extra RViz, add `start_rviz:=false`:
> ```bash
> ros2 launch bimanual_control bimanual_control.launch.py mode:=real start_rviz:=false
> ```

### Step 5: Start capture & execute (Terminal 3)

Open a **new terminal**. This captures the slider preview pose and sends it to the real robot.

```bash
ros2 run bimanual_control capture_and_execute
```

### Step 6: Control the robot

Now you have the full workflow running:

1. **Drag the sliders** in the `joint_state_publisher_gui` window to set a target pose
2. **Watch the ghost robot** in RViz to verify the pose looks correct
3. In Terminal 3 (capture_and_execute), **press Enter** to capture the current slider values
4. The captured joint angles are displayed — **review them**
5. Set the **trajectory duration** (seconds for the motion) or press Enter for default (3s)
6. Type **`y`** to confirm you want to execute
7. Type **`yes`** for the final safety confirmation
8. The real robot moves to the target pose!
9. Repeat from step 1 for the next motion

### Summary: Quick-Reference Commands

| Terminal | Command |
|----------|---------|
| **1 — Hardware** | `ros2 launch openarm_bringup openarm.bimanual.launch.py` |
| **2 — Preview** | `ros2 launch bimanual_control bimanual_control.launch.py mode:=real` |
| **3 — Execute** | `ros2 run bimanual_control capture_and_execute` |

> Your `~/.bashrc` auto-sources both `/opt/ros/humble/setup.bash` and `~/ros2_ws/install/setup.bash`, so no manual sourcing needed in new terminals.

---

## How It Works

```
┌──────────────────────────────────────────────────────────────────┐
│  joint_state_publisher_gui (sliders)                             │
│  Publishes to: /preview_joint_states                             │
└─────────────────────────┬────────────────────────────────────────┘
                          │
          ┌───────────────┴───────────────┐
          ▼                               ▼
┌──────────────────────┐      ┌────────────────────────────────────┐
│ preview_robot_state_ │      │ capture_and_execute                │
│ publisher            │      │ Reads /preview_joint_states        │
│ frame_prefix=preview/│      │ On confirm → sends                 │
│ → ghost TF in RViz   │      │ FollowJointTrajectory to:          │
└──────────────────────┘      │  /left_joint_trajectory_controller │
                              │  /right_joint_trajectory_controller│
                              └────────────────────────────────────┘
                                              │
                                              ▼
                              ┌───────────────────────────────────┐
                              │  Real robot (via ros2_control)    │
                              │  joint_state_broadcaster →        │
                              │  /joint_states → solid robot TF   │
                              └───────────────────────────────────┘

RViz displays:
  - Solid robot (alpha=1.0)       ← real hardware /joint_states
  - Ghost robot (alpha=0.4)       ← preview slider /preview_joint_states
```

**Key design decisions:**
- The slider GUI output is **remapped** to `/preview_joint_states` so it doesn't conflict with the hardware's `/joint_states`
- A separate `preview_robot_state_publisher` with `frame_prefix: "preview/"` creates its own TF tree for the ghost robot
- A `static_transform_publisher` bridges `world → preview/world` so both TF trees share the same origin
- `capture_and_execute` sends `FollowJointTrajectory` action goals **directly** to the hardware controllers — no middleware node needed

---

## Simulation Mode (No Hardware)

If you just want to try the sliders + RViz without any real robot connected:

```bash
# Single terminal, no CAN setup needed:
ros2 launch bimanual_control bimanual_control.launch.py mode:=simulation
```

This starts its own `robot_state_publisher` + `joint_state_publisher_gui` + RViz. Slider movements directly move the robot in RViz. No ghost robot, no hardware.

---

## Troubleshooting

### CAN interfaces not up

```bash
# Check status
ip link show can0
ip link show can1

# Bring up manually
sudo ip link set can0 up type can bitrate 1000000 dbitrate 5000000 fd on
sudo ip link set can1 up type can bitrate 1000000 dbitrate 5000000 fd on

# Monitor CAN traffic
candump can0
```

### `ros2 control` command not found

If running `ros2 control list_controllers` gives an error like:
```
ros2: error: argument ...: invalid choice: 'control'
```

The `ros2controlcli` package is not installed. Fix:

```bash
sudo apt update
sudo apt install ros-humble-ros2controlcli
```

Then open a new terminal and retry.

### Controllers not active

```bash
ros2 control list_controllers
# If controllers show "inactive", the hardware bringup had an issue.
# Restart Terminal 1.
```

### Action servers not found

`capture_and_execute` warns "Action server not available" if the hardware bringup isn't running yet. Make sure Terminal 1 is fully started before Terminal 3.

```bash
# Verify action servers exist:
ros2 action list
# Should include:
#   /left_joint_trajectory_controller/follow_joint_trajectory
#   /right_joint_trajectory_controller/follow_joint_trajectory
```

### Ghost robot doesn't appear in RViz

1. Check that Terminal 2 is running (`mode:=real`)
2. In RViz, verify two `RobotModel` displays exist: one solid, one named `PreviewRobotModel` (alpha=0.4)
3. Both should have `Reliability Policy: Reliable` and `Durability Policy: Transient Local`
4. Both should subscribe to `/robot_description`
5. `PreviewRobotModel` TF Prefix must be `preview` (NO trailing slash — `preview/` causes double-slash `preview//link` errors)
6. Check the preview TF is publishing:
   ```bash
   ros2 run tf2_tools view_frames
   # Look for preview/world, preview/openarm_left_link1, etc.
   ```
7. Verify the static TF bridge connects the two TF trees:
   ```bash
   ros2 run tf2_ros tf2_echo world preview/world
   # Should show identity transform (0,0,0 / 0,0,0,1)
   ```

### Ghost robot doesn't move with sliders

```bash
# Verify the slider GUI is publishing:
ros2 topic echo /preview_joint_states --once

# Verify the preview RSP is running:
ros2 node list | grep preview
# Should show: /preview_robot_state_publisher
```

### Package not found after build

Your `~/.bashrc` should already source the workspace. If a freshly built package
is not found, close the terminal and open a new one (so `.bashrc` re-runs), then:

```bash
ros2 pkg list | grep bimanual
# Should print: bimanual_control
```

### Right arm Joint 1 offset (~0.815 rad)

This is a **known upstream calibration issue** in the OpenArm hardware interface. The hardware encoder zero for `openarm_right_joint1` doesn't match the URDF zero. Do **NOT** fix this by adding a joint origin offset in the URDF — that causes the RViz model to twitch between 0 and 0.815 rad. The proper fix belongs in the `ros2_control` hardware interface (encoder offset parameter).

---

## Known Issues

| Issue | Status | Notes |
|-------|--------|-------|
| Right arm Joint 1 has ~0.815 rad offset | Upstream | URDF calibration issue in `openarm_description` |
| `arm_control_gui` segfaults on Wayland | Won't fix | Tkinter + Wayland incompatibility. Use `capture_and_execute` instead |

---

## Package Structure

```
bimanual_control/
├── bimanual_control/
│   ├── __init__.py
│   ├── bimanual_arm_controller.py   # Main ROS 2 control node
│   ├── arm_control_gui.py           # Tkinter GUI (not used on Wayland)
│   ├── capture_and_execute.py       # Terminal-based preview → execute tool
│   └── test_controller.py           # Test node
├── launch/
│   └── bimanual_control.launch.py   # Launch file (simulation / real modes)
├── config/
│   └── safety_config.yaml           # Safety parameters
├── rviz/
│   └── bimanual_control.rviz        # RViz config (solid + ghost robot)
├── scripts/
│   └── capture_and_execute.py       # Standalone script copy
├── resource/
│   └── bimanual_control
├── package.xml
├── setup.py
├── setup.cfg
├── setup_can.sh                     # CAN interface setup script
└── README.md
```

### Entry points (installed executables)

| Command | Description |
|---------|-------------|
| `ros2 run bimanual_control bimanual_arm_controller` | Main control node |
| `ros2 run bimanual_control capture_and_execute` | Preview → execute tool |
| `ros2 run bimanual_control arm_control_gui` | Tkinter GUI (Wayland issues) |
| `ros2 run bimanual_control test_controller` | Test node |

---

## ROS 2 Topics Reference

### Published by this package

| Topic | Type | Description |
|-------|------|-------------|
| `/preview_joint_states` | `sensor_msgs/JointState` | Slider values (from remapped JSP GUI in real mode) |
| `/gui_joint_command` | `std_msgs/Float64MultiArray` | GUI joint commands |
| `/left_arm_target` | `sensor_msgs/JointState` | Left arm target state |
| `/right_arm_target` | `sensor_msgs/JointState` | Right arm target state |

### Hardware topics (from `openarm_bringup`)

| Topic | Type | Description |
|-------|------|-------------|
| `/joint_states` | `sensor_msgs/JointState` | Real hardware joint positions |
| `/robot_description` | `std_msgs/String` | URDF (Transient Local QoS) |

### Action servers (from hardware controllers)

| Action | Type |
|--------|------|
| `/left_joint_trajectory_controller/follow_joint_trajectory` | `FollowJointTrajectory` |
| `/right_joint_trajectory_controller/follow_joint_trajectory` | `FollowJointTrajectory` |

### Joint names

- Left arm: `openarm_left_joint1` through `openarm_left_joint7`
- Right arm: `openarm_right_joint1` through `openarm_right_joint7`
- Grippers: `openarm_left_finger_joint1`, `openarm_right_finger_joint1`
