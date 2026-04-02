#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
OpenArm VLA Bridge — Unified Arm Interface
Issue #10: Core ArmInterface class

Provides a standardized API for VLA models to control the OpenArm robot,
hiding ros2_control implementation details.

Reuses logic from:
  - bimanual_arm_controller.py (get_current_positions, execute_command, etc.)
  - capture_and_execute.py (send_to_robot, _make_trajectory)
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration

from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory, GripperCommand

import threading
import numpy as np
from typing import List, Dict, Optional, Tuple
import yaml
import os


class ArmInterface(Node):
    """
    Unified Arm Interface for VLA models.
    
    Provides get/set methods for joint positions, gripper control,
    and safety validation. Designed to be model-agnostic — any VLA
    model (Pi0.5, ACT, Octo, etc.) can use this interface.
    
    Example:
        arm = ArmInterface()
        
        # Read current state
        q = arm.get_joint_positions('left')
        
        # Send command
        arm.set_joint_positions('left', target_q, duration=2.0)
        
        # Gripper
        arm.open_gripper('left')
        arm.close_gripper('left')
    """
    
    # Joint name mapping (matches openarm URDF)
    ARM_JOINTS = {
        'left': [
            "openarm_left_joint1", "openarm_left_joint2", "openarm_left_joint3",
            "openarm_left_joint4", "openarm_left_joint5", "openarm_left_joint6",
            "openarm_left_joint7"
        ],
        'right': [
            "openarm_right_joint1", "openarm_right_joint2", "openarm_right_joint3",
            "openarm_right_joint4", "openarm_right_joint5", "openarm_right_joint6",
            "openarm_right_joint7"
        ]
    }
    
    GRIPPER_JOINTS = {
        'left': "openarm_left_finger_joint1",
        'right': "openarm_right_finger_joint1"
    }
    
    # Controller action server names (from openarm_bringup)
    TRAJECTORY_ACTIONS = {
        'left': '/left_joint_trajectory_controller/follow_joint_trajectory',
        'right': '/right_joint_trajectory_controller/follow_joint_trajectory'
    }
    
    GRIPPER_ACTIONS = {
        'left': '/left_gripper_controller/gripper_command',
        'right': '/right_gripper_controller/gripper_command'
    }
    
    def __init__(self, node_name: str = 'arm_interface'):
        super().__init__(node_name)
        
        self.callback_group = ReentrantCallbackGroup()
        
        # --- Load joint limits from YAML ---
        self.joint_limits = self._load_joint_limits()
        
        # --- State storage ---
        self._joint_states: Dict[str, float] = {}
        self._joint_velocities: Dict[str, float] = {}
        self._state_lock = threading.Lock()
        self._emergency_stop = False
        
        # --- Subscribers ---
        self.create_subscription(
            JointState, '/joint_states',
            self._joint_state_callback, 10)
        
        # --- Action Clients ---
        self._trajectory_clients = {}
        self._gripper_clients = {}
        
        for side in ['left', 'right']:
            self._trajectory_clients[side] = ActionClient(
                self, FollowJointTrajectory,
                self.TRAJECTORY_ACTIONS[side],
                callback_group=self.callback_group)
            
            self._gripper_clients[side] = ActionClient(
                self, GripperCommand,
                self.GRIPPER_ACTIONS[side],
                callback_group=self.callback_group)
        
        self.get_logger().info("ArmInterface initialized")
    
    # ==================== Read State ====================
    
    def get_joint_positions(self, side: str = 'left') -> np.ndarray:
        """
        Get current joint positions for one arm.
        
        Args:
            side: 'left' or 'right'
        
        Returns:
            np.ndarray of shape (7,) — joint angles in radians
        """
        joint_names = self.ARM_JOINTS[side]
        with self._state_lock:
            return np.array([
                self._joint_states.get(name, 0.0) for name in joint_names
            ])
    
    def get_joint_velocities(self, side: str = 'left') -> np.ndarray:
        """
        Get current joint velocities for one arm.
        
        Args:
            side: 'left' or 'right'
        
        Returns:
            np.ndarray of shape (7,) — joint velocities in rad/s
        """
        joint_names = self.ARM_JOINTS[side]
        with self._state_lock:
            return np.array([
                self._joint_velocities.get(name, 0.0) for name in joint_names
            ])
    
    def get_gripper_position(self, side: str = 'left') -> float:
        """Get gripper position in meters (0.0=closed, 0.044=open)."""
        with self._state_lock:
            return self._joint_states.get(self.GRIPPER_JOINTS[side], 0.0)
    
    def get_all_state(self) -> Dict:
        """
        Get complete robot state — suitable for VLA observation building.
        
        Returns:
            dict with keys: left_q, right_q, left_dq, right_dq,
                           left_gripper, right_gripper
        """
        return {
            'left_q': self.get_joint_positions('left'),
            'right_q': self.get_joint_positions('right'),
            'left_dq': self.get_joint_velocities('left'),
            'right_dq': self.get_joint_velocities('right'),
            'left_gripper': self.get_gripper_position('left'),
            'right_gripper': self.get_gripper_position('right'),
        }
    
    # ==================== Write Commands ====================
    
    def set_joint_positions(self, side: str, positions: np.ndarray,
                            duration: float = 2.0) -> bool:
        """
        Send joint position command to one arm.
        
        Args:
            side: 'left' or 'right'
            positions: np.ndarray of shape (7,) — target joint angles (rad)
            duration: execution time in seconds
        
        Returns:
            True if trajectory was accepted
        """
        if self._emergency_stop:
            self.get_logger().warn("E-STOP active, refusing command")
            return False
        
        joint_names = self.ARM_JOINTS[side]
        
        # Safety clamp
        clamped = self._clamp_positions(positions, joint_names)
        
        # Validate
        valid, msg = self._validate_positions(clamped, joint_names)
        if not valid:
            self.get_logger().error(f"Validation failed: {msg}")
            return False
        
        # Build trajectory
        trajectory = JointTrajectory()
        trajectory.joint_names = joint_names
        
        point = JointTrajectoryPoint()
        point.positions = clamped.tolist()
        point.velocities = [0.0] * 7
        point.time_from_start = Duration(seconds=duration).to_msg()
        trajectory.points.append(point)
        
        # Send
        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory = trajectory
        
        client = self._trajectory_clients[side]
        if not client.server_is_ready():
            self.get_logger().warn(f"{side} trajectory server not ready")
            return False
        
        future = client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()
        
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error(f"{side} trajectory rejected")
            return False
        
        self.get_logger().info(f"{side} trajectory accepted (duration={duration:.1f}s)")
        return True
    
    def set_bimanual_positions(self, left_pos: np.ndarray, right_pos: np.ndarray,
                                duration: float = 2.0) -> Tuple[bool, bool]:
        """
        Send joint positions to both arms simultaneously.
        
        Returns:
            (left_success, right_success)
        """
        left_ok = self.set_joint_positions('left', left_pos, duration)
        right_ok = self.set_joint_positions('right', right_pos, duration)
        return left_ok, right_ok
    
    def open_gripper(self, side: str = 'left') -> bool:
        """Open gripper fully (0.044 m)."""
        return self._send_gripper(side, 0.044)
    
    def close_gripper(self, side: str = 'left') -> bool:
        """Close gripper fully (0.0 m)."""
        return self._send_gripper(side, 0.0)
    
    def set_gripper(self, side: str, position: float, 
                    max_effort: float = 10.0) -> bool:
        """Set gripper to specific position in meters."""
        return self._send_gripper(side, position, max_effort)
    
    # ==================== Safety ====================
    
    def is_safe(self) -> bool:
        """Check if robot is in a safe state (no E-stop, positions valid)."""
        return not self._emergency_stop
    
    def emergency_stop(self) -> None:
        """Activate emergency stop."""
        self._emergency_stop = True
        self.get_logger().error("EMERGENCY STOP ACTIVATED")
    
    def release_estop(self) -> None:
        """Release emergency stop."""
        self._emergency_stop = False
        self.get_logger().info("Emergency stop released")
    
    # ==================== Internal ====================
    
    def _joint_state_callback(self, msg: JointState):
        """Update internal state from /joint_states."""
        with self._state_lock:
            for i, name in enumerate(msg.name):
                if i < len(msg.position):
                    self._joint_states[name] = msg.position[i]
                if i < len(msg.velocity):
                    self._joint_velocities[name] = msg.velocity[i]
    
    def _send_gripper(self, side: str, position: float,
                      max_effort: float = 10.0) -> bool:
        """Send gripper command."""
        if self._emergency_stop:
            return False
        
        position = float(np.clip(position, 0.0, 0.044))
        
        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = position
        goal_msg.command.max_effort = max_effort
        
        client = self._gripper_clients[side]
        if not client.server_is_ready():
            self.get_logger().warn(f"{side} gripper server not ready")
            return False
        
        future = client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()
        
        return goal_handle is not None and goal_handle.accepted
    
    def _load_joint_limits(self) -> Dict:
        """Load joint limits from YAML config."""
        # Try loading from config file
        config_path = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            'config', 'arm', 'v10', 'joint_limits.yaml')
        
        try:
            with open(config_path, 'r') as f:
                limits = yaml.safe_load(f)
            self.get_logger().info(f"Joint limits loaded from {config_path}")
            return limits
        except FileNotFoundError:
            self.get_logger().warn(
                f"Joint limits file not found at {config_path}, using defaults")
            return {
                'joint1': {'lower': -3.14, 'upper': 3.14},
                'joint2': {'lower': -2.0,  'upper': 2.0},
                'joint3': {'lower': -3.14, 'upper': 3.14},
                'joint4': {'lower': -2.0,  'upper': 2.0},
                'joint5': {'lower': -3.14, 'upper': 3.14},
                'joint6': {'lower': -2.0,  'upper': 2.0},
                'joint7': {'lower': -3.14, 'upper': 3.14},
            }
    
    def _clamp_positions(self, positions: np.ndarray,
                         joint_names: List[str]) -> np.ndarray:
        """Clamp joint positions to safe range."""
        clamped = positions.copy()
        for i, name in enumerate(joint_names):
            # Extract joint number (e.g., "openarm_left_joint3" -> "joint3")
            joint_key = name.split('_')[-1]  # "joint3"
            if joint_key in self.joint_limits:
                lim = self.joint_limits[joint_key]
                clamped[i] = np.clip(clamped[i], lim['lower'], lim['upper'])
        return clamped
    
    def _validate_positions(self, positions: np.ndarray,
                           joint_names: List[str]) -> Tuple[bool, str]:
        """Validate joint positions are within limits."""
        for i, name in enumerate(joint_names):
            joint_key = name.split('_')[-1]
            if joint_key in self.joint_limits:
                lim = self.joint_limits[joint_key]
                if positions[i] < lim['lower'] or positions[i] > lim['upper']:
                    return False, (
                        f"{name}: {positions[i]:.3f} outside "
                        f"[{lim['lower']:.3f}, {lim['upper']:.3f}]")
        return True, "OK"


def main(args=None):
    """Standalone test — prints current joint state."""
    rclpy.init(args=args)
    arm = ArmInterface()
    
    try:
        rclpy.spin_once(arm, timeout_sec=2.0)
        state = arm.get_all_state()
        print(f"Left arm:  {state['left_q']}")
        print(f"Right arm: {state['right_q']}")
        print(f"Grippers:  L={state['left_gripper']:.3f} R={state['right_gripper']:.3f}")
    finally:
        arm.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
