# OpenArm VLA Stress Test Architecture

## 1. EXECUTIVE SUMMARY

The OpenArm VLA Stress Test is an autonomous, 8-hour continuous pick-and-place system featuring a mock Pi0.5 Vision-Language-Action (VLA) model interface and a custom C++ real-time hardware controller. The architecture is decoupled into 4 interconnected ROS 2 packages managing high-level orchestration, state machine logic, trajectory generation, and hard real-time impedance control (using Pinocchio dynamics). Targets the OpenArm 7-DoF hardware plus a 1-DoF gripper (powered by DM-J8009, DM-J4340, and DM-J4310 CAN actuators). A parallel software thermal safety watchdog constantly monitors motor temperatures (MOS/Rotor) to intelligently trigger soft-drop E-stops.

## 2. SYSTEM OVERVIEW DIAGRAM

```text
       [ CAMERA / VISION ]                       [ PARALLEL SAFETY PATH ]
               |                                           |
               | (ROS2 Images/TFs)                         | (Topic: /joint_temperatures)
               v                                           |
  +-------------------------+                   +-------------------------+
  |      openarm_vla      |                   |   thermal_watchdog.cpp  |
  |                         |                   |                         |
  | 1) Camera TF Pub        |                   | - 100Hz Non-RT Loop     |
  | 2) Mock Pi0.5 Inference |                   | - Max Temp Check        |
  | 3) VLA Pose Bridge      |          +------> | - Auto-cooldown logic   |
  +-------------------------+          |        +-------------------------+
               |                       |                   |
               | (Service: /vla/infer) |                   | (Topic: /thermal_estop)
               |                       v                   v         [E-STOP INTERRUPT]
               |              +-----------------------------------------+
               +------------> |         openarm_moveit_stress         |
                              |                                         |
                              | 1) 8-Hour Orchestrator State Machine    |
                              | 2) Parabolic Trajectory Generator       |
                              | 3) MoveIt2 / Collision Scene Manager    |
                              +-----------------------------------------+
                                       |                 |
                  (Action/Trajectory)  |                 |  (Services: Payload & Stiffness)
                                       v                 v
                 +-------------------------------------------------------+
                 |                 openarm_hw_control                  |
                 |                                                       |
                 | 1) RealtimeBuffer (Lock-free queues)                  |
                 | 2) 500Hz RNEA Gravity Comp (Pinocchio)                |
                 | 3) Mass Injection LowPassFilter                       |
                 | 4) Kp/Kd Modifiers (E-Stop Soft-drop)                 |
                 +-------------------------------------------------------+
                                           |
                                           | (Hardware Interface CAN Bus)
                                           v
                          [ PHYSICAL MOTORS (DM-J SERIES) ]
```

## 3. ROS2 NODE/TOPIC/SERVICE GRAPH

**NODE: orchestrator** (Package: `openarm_moveit_stress`)
- **Subscribes**: `/thermal_estop`, `/joint_states`
- **Publishes**: `/stress_test/status`, `/gripper_command`
- **Clients**: `/vla/infer`, `/set_payload_mass`, `/set_z_stiffness`
- **Rate**: Main loop Timer callback runs at 10Hz.

**NODE: vla_pose_bridge** (Package: `openarm_vla_mock`)
- **Clients**: `/vla/infer_raw`
- **Services**: `/vla/infer` (Server)
- **Publishes**: `/vla/grasp_pose`, `/vla/place_pose`

**NODE: vla_mock_server** (Package: `openarm_vla_mock`)
- **Services**: `/vla/infer_raw` (Server)

**NODE: camera_tf_publisher** (Package: `openarm_vla_mock`)
- **Publishes**: `/tf_static` 

**NODE: thermal_watchdog** (Package: `openarm_hw_control`)
- **Subscribes**: `/joint_temperatures`
- **Publishes**: `/thermal_estop`, `/thermal_warning`
- **Services**: `/thermal_watchdog/reset_estop`
- **Rate**: Timer callback 0.2Hz (for logs), subscription callback ~100Hz

**NODE: controller_manager** (Providing `openarm_impedance_controller`)
- **Subscribes**: `/thermal_estop`
- **Publishes**: `~/status`
- **Services**: `~/set_payload_mass`, `~/set_z_stiffness`
- **Rate**: 500Hz hard real-time loop.

## 4. COMPLETE TOPIC COMMUNICATION TABLE

| Topic Name | Message Type | Publisher | Subscriber | Rate | QoS |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `/thermal_estop` | `std_msgs/Bool` | `thermal_watchdog` | `orchestrator`, `impedance_controller` | 100Hz | Reliable |
| `/thermal_warning` | `std_msgs/Bool` | `thermal_watchdog` | (External monitors) | 100Hz | Reliable |
| `/gripper_command` | `std_msgs/Float64` | `orchestrator` | `gripper_controller` | Events | Reliable |
| `/joint_temperatures` | `sensor_msgs/Float64MultiArray` | `openarm_can_driver` | `thermal_watchdog` | 100Hz | Sensor Data |
| `/stress_test/status` | `openarm_msgs/StressTestStatus`| `orchestrator` | (Dashboard / Logger) | 10 Hz | Reliable |
| `/vla/grasp_pose` | `geometry_msgs/PoseStamped` | `vla_pose_bridge` | `orchestrator`, RViz2 | Events | Reliable |
| `~/status` (HW) | `openarm_msgs/StressTestStatus`| `impedance_controller` | (Internal diagnostics) | ~10 Hz | Best Effort |

## 5. SERVICE COMMUNICATION TABLE

| Service Name | Service Type | Provider | Clients |
| :--- | :--- | :--- | :--- |
| `/vla/infer` | `openarm_msgs/InferGraspPlace` | `vla_pose_bridge` | `orchestrator` |
| `/vla/infer_raw` | `openarm_msgs/InferGraspPlace` | `vla_mock_server` | `vla_pose_bridge` |
| `~/set_payload_mass`| `openarm_msgs/SetPayload` | `impedance_controller` | `orchestrator` |
| `~/set_z_stiffness` | `openarm_msgs/SetStiffness` | `impedance_controller` | `orchestrator` |
| `/thermal_watchdog/reset_estop`| `std_srvs/Trigger` | `thermal_watchdog` | (Manual CLI) |

## 6. STATE MACHINE DIAGRAM

```text
                                           +------------+
                                           |    INIT    |
                                           +------------+
                                                 |
                                                 v
  .----------------------------------------> [VLA_INFER] <--------------------------------.
  |                                              | (TIMEOUT: 10s)                         |
  |                                              v                                        |
  |                                        [PLAN_TO_A] <--------------------.             |
  |                                              | (TIMEOUT: 30s)           |             |
  |                                              v                          |             |
  |                                    [SOFT_APPROACH_A] <-----------.      |             |
  |                                              | (TIMEOUT: 30s)    |      |             |
  |                                              v                   |      |             |
  |   +-------------------+                [GRASP_INJECT]            |      |             |
  |   | [ERROR_RECOVERY]  |                      | (TIMEOUT: 10s)    |      |             |
  |   +-------------------+                      v                   |      |             |
  <------ | RETRY LOGIC | <----------------- [PLAN_TO_B]             |      |             |
          +---------------+                      | (TIMEOUT: 30s)    |      |             |
                  |                              v                   |      |             |
           (Max retries)               [SOFT_APPROACH_B]             |      |             |
                  |                              | (TIMEOUT: 30s)    |      |             |
                  v                              v                   |      |             |
  [GLOBAL INTERRUPT: ANY STATE]        [RELEASE_REMOVE] -- ERROR --. | ---- | ----------- |
  | IF /thermal_estop == True |                  | (TIMEOUT: 10s)  | |      |             |
  |           OR              |                  |                 v v      v             v
  | Non-recoverable error     |                  |              +--------------------------+
  +---------------------------+                  |              |     ERROR_DETECTED       |
                  |                              |              +--------------------------+
                  v                              | (Success)
            [E_STOPPED]                          v (Check cycle count & 8H timer)
                  |                              |
      (Kp=0, Disable Motors)                     |------------------- (8H reached) ----.
                  |                              |                                     |
                  v                              |                                     v
          [E_STOP_HOLD]                          |                             [TEST_COMPLETE]
                  |                              |                                     |
     (/thermal_estop == False)                   |                           (Log JSON output)
                  |                              |                                     |
                  `------------------------------'                                     v
                                                                                  [SHUTDOWN]
```

## 7. HARDWARE CONFIGURATION TABLE

**Mechanical & CAN Setup**
| Joint Axis | Hardware Part Number | CAN Bus ID | Function |
| :--- | :--- | :--- | :--- |
| J1 / J2 | Da-Ming DM-J8009 | `01`, `02` | Core Shoulder Base (High Torque) |
| J3 / J4 | Da-Ming DM-J4340 | `03`, `04` | Upper Arm/Elbow Linkage |
| J5 / J6 / J7 | Da-Ming DM-J4310 | `05`, `06`, `07` | Precision Wrist Assembly |
| End-Effector | Da-Ming DM-J4310 | `08` | Gripper Actuator |

**Thermal Management Tiering**
| Trigger Metric | Setpoint | Action Executed | Logic Origin |
| :--- | :--- | :--- | :--- |
| Info Boundary | > `55°C` | Passive Logging | Driver Level |
| Soft Warning | >= `65°C` | Broadcast `/thermal_warning=True` | `thermal_watchdog.cpp` |
| Safety E-Stop | >= `75°C` | Override Mode, Kp=0. Motors disengaged. | `thermal_watchdog` / Orchestrator |
| Auto-Cooldown | < `60°C` | Resets E-Stop `/thermal_estop=False` if stable for 30s. | `thermal_watchdog.cpp` |
| Hardware Fail | >= `85°C` | Physical coil degradation threshold. | Factory Spec |

**Workspace Constraints Registry**
| Boundary Alias | Real-World Coordinate |
| :--- | :--- |
| Floor Ground Plane | `Z = -0.01m` |
| Desk Target Surface | `Z = 0.254m` |
| Trajectory Hover Line | `Z = 0.350m` |
| Trajectory Apex Arc | `Z = 0.450m` |
| Max Spherical Reach | `Radius = 0.640m` from `base_link` |
| Camera `tf` Location | `X = 0.08m`, `Y = 0.00m`, `Z = 0.63m` |

## 8. IMPEDANCE CONTROLLER DETAILS

The `openarm_impedance_controller` is a hard real-time `ros2_control` CommandInterface plugin running at precisely 500Hz inside the controller_manager.

* **Non-RT / RT Division**: 
  The node uses ROS2 Services (`~set_payload_mass` and `~set_z_stiffness`) to capture intents from the Python Orchestrator. To avoid multi-threading mutex blocks that violate RT deadlines, data passes into the 500Hz `update()` loop via `realtime_tools::RealtimeBuffer`.
* **Gravity Compensation (RNEA)**:
  Uses the `pinocchio` library to map joint configurations `q` and velocities `v` to `data_.tau`. The algorithm automatically compensates for changes in the `URDF` payload.
* **Payload Ramping & Mass Injection**:
  To prevent dangerous jerks when the robot grasps a `1.5kg` payload, the `update()` loop utilizes a custom `LowPassFilter`. It interpolates the target mass using an `RC` time constant (e.g., 0.5s), continuously modifying `model_.inertias[link7_id_].mass()` in `pinocchio`.
* **E-Stop Soft-Drop**:
  If the `estop_sub_` RT buffer reads `True`, the controller immediately shortcuts the impedance law: it forces Cartesian `Kp = 0` (removes position/stiffness holding) and enforces a mild joint `Kd = 5.0` (damping) and drops `Tau_FF`, causing a very gentle, gravity-assisted slump over the table.

## 9. BUILD AND RUN INSTRUCTIONS

### Prerequisites
- Ubuntu 22.04 + ROS 2 Humble
- Built binaries for `pinocchio`
- MoveIt 2 core packages & `moveit_py`
- OpenArm CAN driver stack (`openarm_can`)

### Compilation Commands
```bash
# Sourcing foundation
source /opt/ros/humble/setup.bash

# Building the workspace
cd /media/nirvana-ai/New\ Volume/Openarm_VLA_VIC
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### Launch Sequence
(Assumed to run in split terminals or via Custom Launch File)

**Terminal 1 (Hardware / Impedance Controller)**:
```bash
source install/setup.bash
ros2 run openarm_hw_control thermal_watchdog
# (Requires your controller_manager spawner and CAN bridge)
```

**Terminal 2 (Mock VLA System)**:
```bash
source install/setup.bash
ros2 run openarm_vla_mock camera_tf
ros2 run openarm_vla_mock vla_infer
ros2 run openarm_vla_mock vla_pose_bridge
```

**Terminal 3 (Orchestrator)**:
```bash
source install/setup.bash
ros2 run openarm_moveit_stress orchestrator
```

## 10. KNOWN LIMITATIONS AND TODOS

1. **MoveIt 2 Trajectory Execution Replacements**: 
   The Orchestrator's `PLAN_TO_A`, `SOFT_APPROACH`, and `PLAN_TO_B` states are currently simulated using state tracking. You must bind `moveit_py` APIs (`compute_cartesian_path`, `execute`) natively into those states to pass trajectories directly to `/right_joint_trajectory_controller/follow_joint_trajectory`.
2. **Impedance Controller Jacobians**:
   The current reference `C++` code applies `scmd.kp_cartesian_z` uniformly. It must compute the Jacobian Transpose (`J^T`) to mathematically map Cartesian compliance requirements to exact joint Kp/Kd parameters.
3. **Hardware Service Integration**:
   The Gripper is currently toggled by publishing a generic `Float64` to `/gripper_command`. This should ideally wrap an action server or dedicated ROS2 Control gripper plugin.
4. **VLA Bridge Image Stream**:
   The `vla_pose_bridge` parses the `rgb_image` in its service, but RealSense D435i image feed subscriptions are not yet natively forwarding to the Mock Server inside the callbacks.
