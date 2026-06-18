import rclpy
from rclpy.node import Node
import time
import sys
import json
import os
import copy
from datetime import datetime

from openarm_msgs.srv import InferGraspPlace, SetPayload, SetStiffness
from openarm_msgs.msg import StressTestStatus
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64, Bool
from std_srvs.srv import Trigger

from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy
from .collision_scene_manager import CollisionSceneManager
from .parabolic_trajectory import ParabolicTrajectoryPlanner

class StressTestOrchestrator(Node):
    """Agent 1: Chief Architect 8-Hour State Machine"""
    def __init__(self):
        super().__init__('orchestrator')
        
        # Initialize MoveItPy (Loads URDF/SRDF automatically)
        self.moveit = MoveItPy(self, "openarm")
        self.right_arm = self.moveit.get_planning_component("right_arm")
        
        self.scene_manager = CollisionSceneManager(self)
        self.scene_manager.setup_safety_boundaries()
        
        self.trajectory_planner = ParabolicTrajectoryPlanner(self.right_arm)
        
        # ROS Network Setup
        self.vla_client = self.create_client(InferGraspPlace, '/vla/infer')
        self.payload_client = self.create_client(SetPayload, '/set_payload_mass')
        self.stiffness_client = self.create_client(SetStiffness, '/set_z_stiffness')
        
        self.gripper_pub = self.create_publisher(Float64, '/gripper_command', 10)
        self.status_pub = self.create_publisher(StressTestStatus, '/stress_test/status', 10)
        
        # Estop subscription
        self.estop_sub = self.create_subscription(Bool, '/thermal_estop', self.estop_callback, 10)
        self.estop_active = False
        
        # Run state machine timer at 10Hz
        self.create_timer(0.1, self.run_state_machine)
        
        self.state = "VLA_INFER"
        self.previous_state = None
        self.state_start_time = time.time()
        self.action_started = False
        
        self.cycle_count = 0
        self.success_count = 0
        self.fail_count = 0
        self.start_time = time.time()
        self.errors = []
        
        self.cached_grasp = None
        self.cached_place = None
        
        self.MAX_RETRIES = 3
        self.recovery_attempts = 0
        self.TEST_DURATION_HOURS = 8.0
        self.vla_future = None
        
        self.get_logger().info("Orchestrator online. Launching 8-Hour FSM.")

    def estop_callback(self, msg):
        """Handle incoming E-stop signal."""
        if msg.data and not self.estop_active:
            self.get_logger().error("THERMAL ESTOP RECEIVED! Halting FSM immediately.")
            self.estop_active = True
            # Highest priority transition
            if self.state not in ["E_STOPPED", "E_STOP_HOLD", "SHUTDOWN", "TEST_COMPLETE"]:
                self.transition_to("E_STOPPED")
        elif not msg.data and self.estop_active:
            self.estop_active = False
            self.get_logger().info("Thermal Estop condition cleared.")

    def update_hardware_impedance(self, kp, kd, mass=None):
        """Invoke services over C++ RT controller bridge."""
        stiff_req = SetStiffness.Request()
        stiff_req.kp_z = kp
        stiff_req.kd_z = kd
        self.stiffness_client.call_async(stiff_req)
        
        if mass is not None:
            pay_req = SetPayload.Request()
            pay_req.mass_kg = mass
            pay_req.ramp_duration_s = 0.5 
            self.payload_client.call_async(pay_req)

    def transition_to(self, new_state):
        self.previous_state = self.state
        self.state = new_state
        self.state_start_time = time.time()
        self.action_started = False
        self.get_logger().info(f"Transition: {self.previous_state} -> {self.state}")

    def log_error(self, message, recoverable=True):
        self.get_logger().error(f"Error in {self.state}: {message}")
        self.errors.append({
            "cycle": self.cycle_count,
            "state": self.state,
            "error_message": message,
            "timestamp": time.time(),
            "recoverable": recoverable
        })
        self.last_error_recoverable = recoverable
        self.transition_to("ERROR_DETECTED")

    def _get_current_pose(self) -> PoseStamped:
        return self.right_arm.get_current_pose()
        
    def _execute_with_retry(self, plan, max_retries=2) -> bool:
        for i in range(max_retries + 1):
            # plan.trajectory contains the actual trajectory if using compute_cartesian_path
            path_exec = plan if hasattr(plan, 'joint_names') else plan.trajectory
            
            if self.moveit.execute(path_exec, controllers=[]):
                return True
            self.get_logger().warn(f"Execution failed, retrying {i+1}/{max_retries}")
        return False

    def run_state_machine(self):
        """Cyclical State Machine."""
        if self.estop_active and self.state not in ["E_STOPPED", "E_STOP_HOLD", "SHUTDOWN"]:
            return

        current_time = time.time()
        elapsed_total = current_time - self.start_time
        state_elapsed = current_time - self.state_start_time

        # Check for 8-hour time limit
        if elapsed_total >= self.TEST_DURATION_HOURS * 3600 and self.state not in ["TEST_COMPLETE", "SHUTDOWN"]:
            self.get_logger().info("8-Hour duration reached. Ending test safely.")
            self.transition_to("TEST_COMPLETE")
            return

        if self.state == "VLA_INFER":
            if not self.action_started:
                self.action_started = True
                req = InferGraspPlace.Request()
                req.task_prompt = "Pick up object and place it exactly."
                self.vla_future = self.vla_client.call_async(req)
                
            if self.vla_future and self.vla_future.done():
                try:
                    res = self.vla_future.result()
                    if res.success:
                        self.cached_grasp = res.grasp_pose
                        self.cached_place = res.place_pose
                        self.get_logger().info("Inference complete. Planning Parabola.")
                        self.vla_future = None
                        self.transition_to("PLAN_TO_A")
                    else:
                        self.log_error(f"VLA Inference failed: {res.error_message}", recoverable=True)
                except Exception as e:
                    self.log_error(f"VLA inference call exception: {e}", recoverable=True)
            elif state_elapsed > 10.0:
                self.log_error("VLA Inference Timeout (>10s).", recoverable=True)

        elif self.state == "PLAN_TO_A":
            if not self.action_started:
                self.action_started = True
                self.update_hardware_impedance(kp=800.0, kd=40.0)
                
                # MoveIt Execution
                hover_pose = copy.deepcopy(self.cached_grasp)
                hover_pose.pose.position.z = 0.35
                
                plan, fraction = self.trajectory_planner.plan_inverted_u(self._get_current_pose(), hover_pose)
                if fraction < 0.95:
                    self.log_error(f"PLAN_TO_A fraction too low: {fraction:.2f}", recoverable=True)
                else:
                    success = self._execute_with_retry(plan)
                    if not success:
                        self.log_error("PLAN_TO_A execution failed", recoverable=True)
                    else:
                        self.transition_to("SOFT_APPROACH_A")
            elif state_elapsed > 30.0:
                self.log_error("PLAN_TO_A Timeout.", recoverable=True)
            
        elif self.state == "SOFT_APPROACH_A":
            if not self.action_started:
                self.action_started = True
                self.update_hardware_impedance(kp=200.0, kd=20.0)
                
                approach_target = copy.deepcopy(self.cached_grasp)
                approach_target.pose.position.z = 0.254
                
                self.right_arm.set_start_state_to_current_state()
                self.right_arm.set_goal_state(pose_stamped=approach_target, pose_link="openarm_right_link7")
                
                # Plan with reduced velocity
                plan_result = self.right_arm.plan()
                if plan_result:
                    # In moveit_py, we execute plan_result.trajectory
                    success = self._execute_with_retry(plan_result)
                    if success:
                        self.transition_to("GRASP_INJECT")
                    else:
                        self.log_error("SOFT_APPROACH_A execution failed", recoverable=True)
                else:
                    self.log_error("SOFT_APPROACH_A planning failed", recoverable=True)
            elif state_elapsed > 30.0:
                self.log_error("SOFT_APPROACH_A Timeout.", recoverable=True)
            
        elif self.state == "GRASP_INJECT":
            if not self.action_started:
                self.action_started = True
                msg = Float64(); msg.data = 1.0; self.gripper_pub.publish(msg)
                self.get_logger().info("Grasping 1.5kg. Injecting Pinocchio parameters.")
                self.update_hardware_impedance(kp=200.0, kd=20.0, mass=1.5)
            if state_elapsed > 0.5:
                self.transition_to("PLAN_TO_B")
            elif state_elapsed > 10.0:
                self.log_error("GRASP_INJECT Timeout.", recoverable=True)
            
        elif self.state == "PLAN_TO_B":
            if not self.action_started:
                self.action_started = True
                self.update_hardware_impedance(kp=800.0, kd=40.0)
                
                place_hover = copy.deepcopy(self.cached_place)
                place_hover.pose.position.z = 0.35
                
                plan, fraction = self.trajectory_planner.plan_inverted_u(self._get_current_pose(), place_hover)
                if fraction < 0.95:
                    self.log_error(f"PLAN_TO_B fraction too low: {fraction:.2f}", recoverable=True)
                else:
                    success = self._execute_with_retry(plan)
                    if not success:
                        self.log_error("PLAN_TO_B execution failed", recoverable=True)
                    else:
                        self.transition_to("SOFT_APPROACH_B")
            elif state_elapsed > 30.0:
                self.log_error("PLAN_TO_B Timeout.", recoverable=True)

        elif self.state == "SOFT_APPROACH_B":
            if not self.action_started:
                self.action_started = True
                self.update_hardware_impedance(kp=200.0, kd=20.0)
                
                approach_target = copy.deepcopy(self.cached_place)
                approach_target.pose.position.z = 0.254
                
                self.right_arm.set_start_state_to_current_state()
                self.right_arm.set_goal_state(pose_stamped=approach_target, pose_link="openarm_right_link7")
                
                # Plan with reduced velocity
                plan_result = self.right_arm.plan()
                if plan_result:
                    success = self._execute_with_retry(plan_result)
                    if success:
                        self.transition_to("RELEASE_REMOVE")
                    else:
                        self.log_error("SOFT_APPROACH_B execution failed", recoverable=True)
                else:
                    self.log_error("SOFT_APPROACH_B planning failed", recoverable=True)
            elif state_elapsed > 30.0:
                self.log_error("SOFT_APPROACH_B Timeout.", recoverable=True)

        elif self.state == "RELEASE_REMOVE":
            if not self.action_started:
                self.action_started = True
                msg = Float64(); msg.data = 0.0; self.gripper_pub.publish(msg)
                self.update_hardware_impedance(kp=200.0, kd=20.0, mass=0.0)
            if state_elapsed > 0.5:
                self.success_count += 1
                self.cycle_count += 1
                self.recovery_attempts = 0
                self.get_logger().info(f"End Cycle {self.cycle_count}. Restarting.")
                self.transition_to("VLA_INFER")
            elif state_elapsed > 10.0:
                self.log_error("RELEASE_REMOVE Timeout.", recoverable=True)
                
        # --- ERROR & SAFETY STATES ---
        elif self.state == "ERROR_DETECTED":
            if self.last_error_recoverable and self.recovery_attempts < self.MAX_RETRIES:
                self.transition_to("ERROR_RECOVERY")
            else:
                self.get_logger().error("Non-recoverable error or max retries exceeded! Escalating to E_STOPPED.")
                self.transition_to("E_STOPPED")
                
        elif self.state == "ERROR_RECOVERY":
            if not self.action_started:
                self.action_started = True
                self.recovery_attempts += 1
                self.vla_future = None
                self.get_logger().info(f"Recovery attempt {self.recovery_attempts}/{self.MAX_RETRIES}")
                
                # Simple retry logic based on previous state
                if self.previous_state in ["VLA_INFER", "PLAN_TO_A", "SOFT_APPROACH_A", "GRASP_INJECT"]:
                    self.transition_to("PLAN_TO_A") # back off and replay cycle slowly
                elif self.previous_state in ["PLAN_TO_B", "SOFT_APPROACH_B", "RELEASE_REMOVE"]:
                    self.transition_to("PLAN_TO_B")
                else:
                    self.transition_to("VLA_INFER")

        elif self.state == "E_STOPPED":
            if not self.action_started:
                self.action_started = True
                self.fail_count += 1
                self.cycle_count += 1
                self.get_logger().warn("Disabling motors via Impedance Controller Kp=0.")
                self.update_hardware_impedance(kp=0.0, kd=5.0)
            if state_elapsed > 0.5:
                self.transition_to("E_STOP_HOLD")

        elif self.state == "E_STOP_HOLD":
            # Wait for manual intervention or the thermal watchdog to clear
            if not self.estop_active:
                self.get_logger().info("E_STOP cleared. Resuming test.")
                self.recovery_attempts = 0
                self.transition_to("VLA_INFER")

        elif self.state == "TEST_COMPLETE":
            if not self.action_started:
                self.action_started = True
                self.get_logger().info("Calculating stats and disabling motors.")
                self.update_hardware_impedance(kp=0.0, kd=5.0)
                
                stats = {
                    "duration_hours": elapsed_total / 3600.0,
                    "cycle_count": self.cycle_count,
                    "success_count": self.success_count,
                    "fail_count": self.fail_count,
                    "errors": self.errors
                }
                
                # Write to tmp
                filename = f"/tmp/stress_test_stats_{datetime.now().strftime('%Y%m%d_%H%M%S')}.json"
                try:
                    with open(filename, 'w') as f:
                        json.dump(stats, f, indent=2)
                    self.get_logger().info(f"Stats saved to {filename}")
                except Exception as e:
                    self.get_logger().error(f"Failed to save stats: {e}")
                    
            if state_elapsed > 2.0:
                self.transition_to("SHUTDOWN")

        elif self.state == "SHUTDOWN":
            self.get_logger().info("Test completed cleanly. Node exiting.")
            rclpy.shutdown()
            sys.exit(0)

        # Publish Status Message consistently
        status = StressTestStatus()
        status.cycle_count = self.cycle_count
        status.current_state = self.state
        status.elapsed_hours = elapsed_total / 3600.0
        status.thermal_estop_active = self.estop_active
        # Additional placeholders
        status.max_temperature = 0.0
        status.last_cycle_duration_s = 0.0
        status.current_payload_kg = 0.0
        
        self.status_pub.publish(status)

def main(args=None):
    rclpy.init(args=args)
    orch = StressTestOrchestrator()
    try:
        rclpy.spin(orch)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()
