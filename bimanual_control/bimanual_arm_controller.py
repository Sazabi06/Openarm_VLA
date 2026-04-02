#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Bimanual Arm Position Control Node for ROS2

Features:
- Receives joint angle commands from GUI
- Supports RViz simulation mode and real robot mode
- Implements safety check mechanisms
- Publishes trajectory messages to ros2_control controllers

Author: Weibo G
Date: 2026
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration

from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory, GripperCommand
from std_msgs.msg import Bool, Float64MultiArray
from std_srvs.srv import SetBool, Trigger

import threading
import numpy as np
from typing import List, Dict, Optional
from dataclasses import dataclass
from enum import Enum
import time


class ArmMode(Enum):
    """Arm Operation Mode"""
    SIMULATION = "simulation"  # RViz simulation mode
    REAL = "real"              # Real robot mode


@dataclass
class JointLimits:
    """Joint Limit Parameters"""
    name: str
    lower: float  # rad
    upper: float  # rad
    velocity: float  # rad/s
    effort: float  # Nm


@dataclass
class SafetyConfig:
    """Safety Configuration Parameters"""
    max_velocity: float = 1.0  # Max velocity limit rad/s
    max_acceleration: float = 2.0  # Max acceleration limit rad/s^2
    confirmation_required: bool = True  # Confirmation required
    velocity_scaling: float = 0.5  # Velocity scaling factor (0-1)
    emergency_stop_timeout: float = 0.5  # Emergency stop timeout


class BimanualArmController(Node):
    """
    Bimanual Arm Controller Node
    
    Functions:
    1. Manage joint states and control for left/right arms
    2. Provide simulation/real mode switching
    3. Implement safety check mechanisms
    4. Communicate with ros2_control controllers
    """
    
    # Joint Name Definitions (based on OpenArm URDF)
    LEFT_ARM_JOINTS = [
        "openarm_left_joint1", "openarm_left_joint2", "openarm_left_joint3",
        "openarm_left_joint4", "openarm_left_joint5", "openarm_left_joint6",
        "openarm_left_joint7"
    ]
    
    RIGHT_ARM_JOINTS = [
        "openarm_right_joint1", "openarm_right_joint2", "openarm_right_joint3",
        "openarm_right_joint4", "openarm_right_joint5", "openarm_right_joint6",
        "openarm_right_joint7"
    ]
    
    LEFT_GRIPPER_JOINTS = ["openarm_left_finger_joint1"]
    RIGHT_GRIPPER_JOINTS = ["openarm_right_finger_joint1"]
    
    # Default Joint Limits (based on OpenArm V10 specs)
    DEFAULT_JOINT_LIMITS = {
        "joint1": (-3.14, 3.14, 2.0, 100.0),
        "joint2": (-2.0, 2.0, 2.0, 100.0),
        "joint3": (-3.14, 3.14, 2.0, 100.0),
        "joint4": (-2.0, 2.0, 2.0, 100.0),
        "joint5": (-3.14, 3.14, 2.0, 100.0),
        "joint6": (-2.0, 2.0, 2.0, 100.0),
        "joint7": (-3.14, 3.14, 2.0, 100.0),
        "finger_joint1": (0.0, 0.044, 0.1, 10.0),  # gripper in meters
    }
    
    def __init__(self):
        super().__init__('bimanual_arm_controller')
        
        # Declare Parameters
        self.declare_parameter('mode', 'simulation')  # 'simulation' or 'real'
        self.declare_parameter('left_arm_namespace', 'left_arm')
        self.declare_parameter('right_arm_namespace', 'right_arm')
        self.declare_parameter('trajectory_duration', 2.0)  # Default trajectory duration
        self.declare_parameter('safety_confirmation', True)
        self.declare_parameter('velocity_scaling', 0.5)
        
        # Get Parameters
        mode_str = self.get_parameter('mode').value
        self.mode = ArmMode.SIMULATION if mode_str == 'simulation' else ArmMode.REAL
        self.left_ns = self.get_parameter('left_arm_namespace').value
        self.right_ns = self.get_parameter('right_arm_namespace').value
        self.trajectory_duration = self.get_parameter('trajectory_duration').value
        
        # Safety Config
        self.safety_config = SafetyConfig(
            confirmation_required=self.get_parameter('safety_confirmation').value,
            velocity_scaling=self.get_parameter('velocity_scaling').value
        )
        
        # Callback Group
        self.callback_group = ReentrantCallbackGroup()
        
        # Current Joint States
        self.left_arm_state: Dict[str, float] = {j: 0.0 for j in self.LEFT_ARM_JOINTS}
        self.right_arm_state: Dict[str, float] = {j: 0.0 for j in self.RIGHT_ARM_JOINTS}
        self.left_gripper_state: float = 0.0
        self.right_gripper_state: float = 0.0
        
        # State Lock
        self.state_lock = threading.Lock()
        
        # Emergency Stop Flag
        self.emergency_stop = False
        
        # Create Action Clients
        self._setup_action_clients()
        
        # Create Publishers
        self._setup_publishers()
        
        # Create Subscribers
        self._setup_subscribers()
        
        # Create Services
        self._setup_services()
        
        # Joint Limits
        self.joint_limits = self._setup_joint_limits()
        
        self.get_logger().info(
            f"BimanualArmController initialized in {self.mode.value} mode\n"
            f"Left arm namespace: {self.left_ns}\n"
            f"Right arm namespace: {self.right_ns}\n"
            f"Safety confirmation: {self.safety_config.confirmation_required}"
        )
    
    def _setup_action_clients(self):
        """Setup Action Clients"""
        # Left Arm Trajectory Controller (matches official OpenArm controller names)
        # See: openarm_v10_bimanual_controllers.yaml
        self.left_arm_client = ActionClient(
            self, FollowJointTrajectory,
            '/left_joint_trajectory_controller/follow_joint_trajectory',
            callback_group=self.callback_group
        )
        
        # Right Arm Trajectory Controller
        self.right_arm_client = ActionClient(
            self, FollowJointTrajectory,
            '/right_joint_trajectory_controller/follow_joint_trajectory',
            callback_group=self.callback_group
        )
        
        # Gripper controllers (GripperActionController)
        self.left_gripper_client = ActionClient(
            self, GripperCommand,
            '/left_gripper_controller/gripper_command',
            callback_group=self.callback_group
        )
        self.right_gripper_client = ActionClient(
            self, GripperCommand,
            '/right_gripper_controller/gripper_command',
            callback_group=self.callback_group
        )
        
        # Wait for controllers (non-blocking — real hardware may not be up yet)
        self.get_logger().info(
            "Waiting for action servers:\n"
            "  /left_joint_trajectory_controller/follow_joint_trajectory\n"
            "  /right_joint_trajectory_controller/follow_joint_trajectory\n"
            "  /left_gripper_controller/gripper_command\n"
            "  /right_gripper_controller/gripper_command")
        left_ok = self.left_arm_client.wait_for_server(timeout_sec=5.0)
        right_ok = self.right_arm_client.wait_for_server(timeout_sec=5.0)
        left_grip_ok = self.left_gripper_client.wait_for_server(timeout_sec=5.0)
        right_grip_ok = self.right_gripper_client.wait_for_server(timeout_sec=5.0)
        if left_ok and right_ok and left_grip_ok and right_grip_ok:
            self.get_logger().info("All action servers connected (arms + grippers)!")
        else:
            missing = []
            if not left_ok: missing.append('left_arm')
            if not right_ok: missing.append('right_arm')
            if not left_grip_ok: missing.append('left_gripper')
            if not right_grip_ok: missing.append('right_gripper')
            self.get_logger().warn(
                f"Action servers not found within timeout: {missing}. "
                "Make sure OpenArm bringup is running: "
                "ros2 launch openarm_bringup openarm.bimanual.launch.py")
    
    def _setup_publishers(self):
        """Setup Publishers"""
        # Publish target joint states (for RViz visualization)
        self.left_target_pub = self.create_publisher(
            JointState, '/left_arm_target', 10)
        self.right_target_pub = self.create_publisher(
            JointState, '/right_arm_target', 10)
        
        # Publish safety status
        self.safety_status_pub = self.create_publisher(
            Bool, '/safety_status', 10)
        
        # Publish mode status
        self.mode_pub = self.create_publisher(
            Bool, '/real_mode_enabled', 10)  # True = real, False = sim
    
    def _setup_subscribers(self):
        """Setup Subscribers"""
        # Subscribe to current joint states
        self.left_state_sub = self.create_subscription(
            JointState, f'/{self.left_ns}/joint_states',
            self._left_state_callback, 10)
        self.right_state_sub = self.create_subscription(
            JointState, f'/{self.right_ns}/joint_states',
            self._right_state_callback, 10)
        
        # Subscribe to GUI commands
        self.gui_command_sub = self.create_subscription(
            Float64MultiArray, '/gui_joint_command',
            self._gui_command_callback, 10)
    
    def _setup_services(self):
        """Setup Services"""
        # Emergency stop service
        self.emergency_stop_srv = self.create_service(
            SetBool, '/emergency_stop',
            self._emergency_stop_callback)
        
        # Mode switch service
        self.mode_switch_srv = self.create_service(
            SetBool, '/switch_mode',
            self._mode_switch_callback)
        
        # Get status service
        self.get_status_srv = self.create_service(
            Trigger, '/get_status',
            self._get_status_callback)
    
    def _setup_joint_limits(self) -> Dict[str, JointLimits]:
        """Setup Joint Limits"""
        limits = {}
        for i, joint in enumerate(self.LEFT_ARM_JOINTS):
            joint_type = f"joint{i+1}"
            lower, upper, vel, eff = self.DEFAULT_JOINT_LIMITS[joint_type]
            limits[joint] = JointLimits(joint, lower, upper, vel, eff)
        
        for i, joint in enumerate(self.RIGHT_ARM_JOINTS):
            joint_type = f"joint{i+1}"
            lower, upper, vel, eff = self.DEFAULT_JOINT_LIMITS[joint_type]
            limits[joint] = JointLimits(joint, lower, upper, vel, eff)
        
        # Gripper limits
        limits[self.LEFT_GRIPPER_JOINTS[0]] = JointLimits(
            self.LEFT_GRIPPER_JOINTS[0], 0.0, 0.044, 0.1, 10.0)
        limits[self.RIGHT_GRIPPER_JOINTS[0]] = JointLimits(
            self.RIGHT_GRIPPER_JOINTS[0], 0.0, 0.044, 0.1, 10.0)
        
        return limits
    
    def _left_state_callback(self, msg: JointState):
        """Left Arm State Callback"""
        with self.state_lock:
            for name, pos in zip(msg.name, msg.position):
                if name in self.LEFT_ARM_JOINTS:
                    self.left_arm_state[name] = pos
    
    def _right_state_callback(self, msg: JointState):
        """Right Arm State Callback"""
        with self.state_lock:
            for name, pos in zip(msg.name, msg.position):
                if name in self.RIGHT_ARM_JOINTS:
                    self.right_arm_state[name] = pos
    
    def _gui_command_callback(self, msg: Float64MultiArray):
        """Handle GUI Commands"""
        # Parse command data
        # Format: [left_j1, left_j2, ..., left_j7, right_j1, right_j2, ..., right_j7, 
        #        left_gripper, right_gripper]
        if len(msg.data) < 16:
            self.get_logger().error("Invalid command data length")
            return
        
        left_positions = list(msg.data[0:7])
        right_positions = list(msg.data[7:14])
        left_gripper = msg.data[14]
        right_gripper = msg.data[15]
        
        self.execute_command(left_positions, right_positions, left_gripper, right_gripper)
    
    def _emergency_stop_callback(self, request, response):
        """Emergency Stop Callback"""
        self.emergency_stop = request.data
        if self.emergency_stop:
            self.get_logger().warn("EMERGENCY STOP ACTIVATED!")
        else:
            self.get_logger().info("Emergency stop released")
        response.success = True
        response.message = f"Emergency stop: {self.emergency_stop}"
        return response
    
    def _mode_switch_callback(self, request, response):
        """Mode Switch Callback"""
        new_mode = ArmMode.REAL if request.data else ArmMode.SIMULATION
        if new_mode != self.mode:
            self.mode = new_mode
            self.get_logger().info(f"Switched to {self.mode.value} mode")
            response.success = True
            response.message = f"Mode: {self.mode.value}"
        else:
            response.success = False
            response.message = f"Already in {self.mode.value} mode"
        return response
    
    def _get_status_callback(self, request, response):
        """Get Status Callback"""
        with self.state_lock:
            left_pos = [self.left_arm_state[j] for j in self.LEFT_ARM_JOINTS]
            right_pos = [self.right_arm_state[j] for j in self.RIGHT_ARM_JOINTS]
        
        response.success = True
        response.message = (
            f"Mode: {self.mode.value}\n"
            f"Emergency stop: {self.emergency_stop}\n"
            f"Left arm: {left_pos}\n"
            f"Right arm: {right_pos}"
        )
        return response
    
    def validate_joint_positions(self, positions: List[float], 
                                  joint_names: List[str]) -> tuple[bool, str]:
        """
        Validate if joint positions are within limits
        
        Returns:
            (is_valid, error_message)
        """
        for pos, name in zip(positions, joint_names):
            if name not in self.joint_limits:
                return False, f"Unknown joint: {name}"
            
            limit = self.joint_limits[name]
            if pos < limit.lower or pos > limit.upper:
                return False, (
                    f"Joint {name} position {pos:.3f} out of limits "
                    f"[{limit.lower:.3f}, {limit.upper:.3f}]"
                )
        
        return True, "OK"
    
    def clamp_joint_positions(self, positions: List[float], 
                               joint_names: List[str]) -> List[float]:
        """Clamp joint positions to safe range"""
        clamped = []
        for pos, name in zip(positions, joint_names):
            if name in self.joint_limits:
                limit = self.joint_limits[name]
                clamped.append(np.clip(pos, limit.lower, limit.upper))
            else:
                clamped.append(pos)
        return clamped
    
    def create_trajectory(self, joint_names: List[str], 
                          positions: List[float],
                          duration_sec: float) -> JointTrajectory:
        """
        Create JointTrajectory message
        
        Args:
            joint_names: List of joint names
            positions: List of target positions
            duration_sec: Execution duration (seconds)
        
        Returns:
            JointTrajectory message
        """
        trajectory = JointTrajectory()
        trajectory.joint_names = joint_names
        
        point = JointTrajectoryPoint()
        point.positions = positions
        point.velocities = [0.0] * len(positions)  # End with zero velocity
        point.accelerations = [0.0] * len(positions)
        
        # Set duration
        point.time_from_start = Duration(seconds=duration_sec).to_msg()
        
        trajectory.points.append(point)
        return trajectory
    
    def send_trajectory(self, client: ActionClient, 
                        trajectory: JointTrajectory,
                        side: str) -> bool:
        """
        Send trajectory to controller
        
        Args:
            client: Action client
            trajectory: Joint trajectory
            side: 'left' or 'right' (for logging)
        
        Returns:
            True if sent successfully
        """
        if self.emergency_stop:
            self.get_logger().warn("Cannot execute: Emergency stop is active!")
            return False
        
        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory = trajectory
        
        # Send goal
        self.get_logger().info(f"Sending {side} arm trajectory...")
        
        send_goal_future = client.send_goal_async(
            goal_msg,
            feedback_callback=lambda f: self._feedback_callback(f, side)
        )
        
        # Wait for result
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()
        
        if not goal_handle.accepted:
            self.get_logger().error(f"{side.capitalize()} arm goal rejected!")
            return False
        
        self.get_logger().info(f"{side.capitalize()} arm goal accepted")
        
        # Get result
        get_result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, get_result_future)
        result = get_result_future.result()
        
        if result.result.error_code == 0:
            self.get_logger().info(f"{side.capitalize()} arm trajectory completed!")
            return True
        else:
            self.get_logger().error(
                f"{side.capitalize()} arm trajectory failed with error code: "
                f"{result.result.error_code}"
            )
            return False
    
    def _feedback_callback(self, feedback, side: str):
        """Trajectory execution feedback callback"""
        # Can handle feedback info here
        pass
    
    def send_gripper_command(self, client: ActionClient,
                             position: float, side: str,
                             max_effort: float = 10.0) -> bool:
        """
        Send a GripperCommand to a gripper controller.
        
        Args:
            client: GripperCommand ActionClient
            position: target position in meters (0.0 = closed, 0.044 = open)
            side: 'left' or 'right' (for logging)
            max_effort: maximum effort (Nm)
        
        Returns:
            True if command succeeded
        """
        if self.emergency_stop:
            self.get_logger().warn("Cannot execute gripper: Emergency stop is active!")
            return False
        
        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = position
        goal_msg.command.max_effort = max_effort
        
        self.get_logger().info(
            f"Sending {side} gripper command: position={position:.4f} m")
        
        send_goal_future = client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()
        
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(f"{side.capitalize()} gripper goal rejected!")
            return False
        
        self.get_logger().info(f"{side.capitalize()} gripper goal accepted")
        
        get_result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, get_result_future)
        result = get_result_future.result()
        
        if result is not None:
            self.get_logger().info(
                f"{side.capitalize()} gripper reached position "
                f"{result.result.position:.4f} m")
            return True
        else:
            self.get_logger().error(f"{side.capitalize()} gripper command failed!")
            return False
    
    def execute_command(self, left_positions: List[float], 
                        right_positions: List[float],
                        left_gripper: float = 0.0,
                        right_gripper: float = 0.0,
                        duration: Optional[float] = None) -> dict:
        """
        Execute Bimanual Position Command
        
        Args:
            left_positions: Left arm 7 joint positions (rad)
            right_positions: Right arm 7 joint positions (rad)
            left_gripper: Left gripper position (m)
            right_gripper: Right gripper position (m)
            duration: Execution duration (seconds), None uses default
        
        Returns:
            Execution result dict
        """
        if duration is None:
            duration = self.trajectory_duration
        
        # Apply velocity scaling
        duration = duration / self.safety_config.velocity_scaling
        
        result = {
            'success': False,
            'left_sent': False,
            'right_sent': False,
            'message': ''
        }
        
        # Validate input
        if len(left_positions) != 7 or len(right_positions) != 7:
            result['message'] = "Invalid position array length (expected 7 each)"
            return result
        
        # Clamp joint positions
        left_positions = self.clamp_joint_positions(left_positions, self.LEFT_ARM_JOINTS)
        right_positions = self.clamp_joint_positions(right_positions, self.RIGHT_ARM_JOINTS)
        
        # Validate
        valid, msg = self.validate_joint_positions(left_positions, self.LEFT_ARM_JOINTS)
        if not valid:
            result['message'] = f"Left arm validation failed: {msg}"
            return result
        
        valid, msg = self.validate_joint_positions(right_positions, self.RIGHT_ARM_JOINTS)
        if not valid:
            result['message'] = f"Right arm validation failed: {msg}"
            return result
        
        # Publish target states (for RViz visualization)
        self._publish_target_states(left_positions, right_positions, left_gripper, right_gripper)
        
        # If simulation mode, only publish visualization
        if self.mode == ArmMode.SIMULATION:
            result['success'] = True
            result['message'] = "Simulation mode: Target positions published to RViz"
            self.get_logger().info("Simulation mode: Visualizing target positions")
            return result
        
        # Real mode: Send trajectory to controllers
        self.get_logger().info("Real mode: Executing trajectory on hardware...")
        
        # Create trajectories
        left_trajectory = self.create_trajectory(
            self.LEFT_ARM_JOINTS, left_positions, duration)
        right_trajectory = self.create_trajectory(
            self.RIGHT_ARM_JOINTS, right_positions, duration)
        
        # Send trajectories (parallel)
        left_success = self.send_trajectory(
            self.left_arm_client, left_trajectory, "left")
        right_success = self.send_trajectory(
            self.right_arm_client, right_trajectory, "right")
        
        # Send gripper commands
        left_grip_clamped = np.clip(left_gripper, 0.0, 0.044)
        right_grip_clamped = np.clip(right_gripper, 0.0, 0.044)
        left_grip_success = self.send_gripper_command(
            self.left_gripper_client, left_grip_clamped, "left")
        right_grip_success = self.send_gripper_command(
            self.right_gripper_client, right_grip_clamped, "right")
        
        result['left_sent'] = left_success
        result['right_sent'] = right_success
        result['success'] = left_success and right_success
        result['message'] = (
            f"Left arm: {'OK' if left_success else 'FAILED'}, "
            f"Right arm: {'OK' if right_success else 'FAILED'}, "
            f"Left gripper: {'OK' if left_grip_success else 'FAILED'}, "
            f"Right gripper: {'OK' if right_grip_success else 'FAILED'}"
        )
        
        return result
    
    def _publish_target_states(self, left_pos: List[float], right_pos: List[float],
                                left_gripper: float, right_gripper: float):
        """Publish target joint states"""
        # Left Arm
        left_msg = JointState()
        left_msg.header.stamp = self.get_clock().now().to_msg()
        left_msg.name = self.LEFT_ARM_JOINTS + self.LEFT_GRIPPER_JOINTS
        left_msg.position = left_pos + [left_gripper]
        self.left_target_pub.publish(left_msg)
        
        # Right Arm
        right_msg = JointState()
        right_msg.header.stamp = self.get_clock().now().to_msg()
        right_msg.name = self.RIGHT_ARM_JOINTS + self.RIGHT_GRIPPER_JOINTS
        right_msg.position = right_pos + [right_gripper]
        self.right_target_pub.publish(right_msg)
        
        # Publish mode status
        mode_msg = Bool()
        mode_msg.data = (self.mode == ArmMode.REAL)
        self.mode_pub.publish(mode_msg)
    
    def get_current_positions(self) -> dict:
        """Get Current Joint Positions"""
        with self.state_lock:
            return {
                'left': [self.left_arm_state[j] for j in self.LEFT_ARM_JOINTS],
                'right': [self.right_arm_state[j] for j in self.RIGHT_ARM_JOINTS],
                'left_gripper': self.left_gripper_state,
                'right_gripper': self.right_gripper_state
            }


def main(args=None):
    """Main Function"""
    rclpy.init(args=args)
    
    controller = BimanualArmController()
    
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        controller.get_logger().info("Shutting down...")
    finally:
        controller.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
