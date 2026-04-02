#!/usr/bin/env python3
"""
Pick-Place Demo with Arm Controller Integration
Issue #15: Connect vision pick-place pipeline with BimanualArmController

Upgrades the original GRASP_READY state from logging-only to actual
arm control execution via ArmInterface.

Original: vision/pick_place_demo.py (state machine only, no arm control)
This version: Full execution through vla_bridge/arm_interface.py

Usage:
    ros2 launch openarm_vla_control camera_bringup.launch.py
    ros2 run openarm_vla_control pick_place_integrated
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseArray
from std_msgs.msg import String

import numpy as np
from typing import Optional, List
from enum import Enum

# Import arm interface
from vla_bridge.arm_interface import ArmInterface


class DemoState(Enum):
    WAITING = "waiting"
    OBJECT_DETECTED = "object_detected"
    GRASP_PLANNING = "grasp_planning"
    MOVING_TO_PRE_GRASP = "moving_to_pre_grasp"
    OPENING_GRIPPER = "opening_gripper"
    APPROACHING = "approaching"
    CLOSING_GRIPPER = "closing_gripper"
    LIFTING = "lifting"
    MOVING_TO_PLACE = "moving_to_place"
    PLACING = "placing"
    COMPLETED = "completed"
    ERROR = "error"


class PickPlaceIntegrated(Node):
    """
    Integrated pick-place demo that actually controls the robot.
    
    State machine:
        WAITING -> OBJECT_DETECTED -> GRASP_PLANNING -> MOVING_TO_PRE_GRASP
        -> OPENING_GRIPPER -> APPROACHING -> CLOSING_GRIPPER -> LIFTING
        -> MOVING_TO_PLACE -> PLACING -> COMPLETED
    """
    
    # Place location (above and to the side of pick location)
    PLACE_OFFSET = np.array([0.0, 0.15, 0.05])  # meters offset from pick
    LIFT_HEIGHT = 0.10   # meters to lift above grasp point
    
    def __init__(self):
        super().__init__('pick_place_integrated')
        
        # Parameters
        self.declare_parameter('arm_side', 'left')
        self.declare_parameter('pre_grasp_offset_z', 0.10)  # meters above object
        self.declare_parameter('approach_speed_duration', 3.0)  # seconds
        self.declare_parameter('grasp_duration', 1.0)
        
        self.arm_side = self.get_parameter('arm_side').value
        self.pre_grasp_z = self.get_parameter('pre_grasp_offset_z').value
        self.approach_duration = self.get_parameter('approach_speed_duration').value
        self.grasp_duration = self.get_parameter('grasp_duration').value
        
        # State
        self.state = DemoState.WAITING
        self.object_pose: Optional[Pose] = None
        self.grasp_poses: Optional[List[Pose]] = None
        self.pick_joint_angles: Optional[np.ndarray] = None
        
        # Arm interface (created separately to allow shared node context)
        self._arm: Optional[ArmInterface] = None
        
        # Subscribers
        self.create_subscription(
            PoseArray, '/object_poses', self._object_callback, 10)
        self.create_subscription(
            PoseArray, '/grasp_poses', self._grasp_callback, 10)
        
        # Publishers
        self.status_pub = self.create_publisher(String, '/demo_status', 10)
        
        # State machine timer
        self.timer = self.create_timer(1.0, self._state_machine_tick)
        
        self.get_logger().info(
            f'Pick-Place Integrated Demo started (arm_side={self.arm_side})')
        self.get_logger().info('Waiting for objects...')
    
    def _get_arm(self) -> ArmInterface:
        """Lazy-init arm interface."""
        if self._arm is None:
            self._arm = ArmInterface('arm_interface_pick_place')
        return self._arm
    
    def _object_callback(self, msg: PoseArray):
        """Receive object poses from detector."""
        if len(msg.poses) > 0 and self.state == DemoState.WAITING:
            self.object_pose = msg.poses[0]
            self.get_logger().info(
                f'Object at: ({self.object_pose.position.x:.3f}, '
                f'{self.object_pose.position.y:.3f}, '
                f'{self.object_pose.position.z:.3f})')
            self.state = DemoState.OBJECT_DETECTED
    
    def _grasp_callback(self, msg: PoseArray):
        """Receive grasp poses from planner."""
        if len(msg.poses) > 0 and self.state == DemoState.OBJECT_DETECTED:
            self.grasp_poses = list(msg.poses)
            self.get_logger().info(f'Received {len(msg.poses)} grasp poses')
            self.state = DemoState.GRASP_PLANNING
    
    def _state_machine_tick(self):
        """Main state machine loop."""
        status = String()
        status.data = self.state.value
        
        try:
            if self.state == DemoState.WAITING:
                pass  # Waiting for object detection
            
            elif self.state == DemoState.OBJECT_DETECTED:
                status.data = 'Object detected, waiting for grasp plan...'
            
            elif self.state == DemoState.GRASP_PLANNING:
                self._plan_grasp()
            
            elif self.state == DemoState.MOVING_TO_PRE_GRASP:
                self._move_to_pre_grasp()
            
            elif self.state == DemoState.OPENING_GRIPPER:
                self._open_gripper()
            
            elif self.state == DemoState.APPROACHING:
                self._approach_object()
            
            elif self.state == DemoState.CLOSING_GRIPPER:
                self._close_gripper()
            
            elif self.state == DemoState.LIFTING:
                self._lift_object()
            
            elif self.state == DemoState.MOVING_TO_PLACE:
                self._move_to_place()
            
            elif self.state == DemoState.PLACING:
                self._place_object()
            
            elif self.state == DemoState.COMPLETED:
                status.data = 'Pick-place completed!'
                self.get_logger().info('=== PICK-PLACE COMPLETED ===')
                self.timer.cancel()  # Stop timer
            
            elif self.state == DemoState.ERROR:
                status.data = 'Error occurred — manual intervention needed'
        
        except Exception as e:
            self.get_logger().error(f'State machine error: {e}')
            self.state = DemoState.ERROR
            status.data = f'Error: {e}'
        
        self.status_pub.publish(status)
    
    def _plan_grasp(self):
        """Convert grasp pose to joint angles.
        NOTE: Currently uses a placeholder — requires IK solver for real use."""
        self.get_logger().info('Planning grasp trajectory...')
        
        # TODO: Replace with actual IK solver (PyKDL or Pinocchio)
        # For now, use a safe pre-grasp configuration
        # This is a placeholder "reaching forward" pose
        self.pick_joint_angles = np.array([
            0.0, 0.8, 0.0, -1.2, 0.0, 0.6, 0.0
        ])
        
        self.get_logger().info(
            f'Grasp joint angles (placeholder): {self.pick_joint_angles.round(2)}')
        self.get_logger().warn(
            'Using placeholder IK — replace with real IK solver for production')
        
        self.state = DemoState.MOVING_TO_PRE_GRASP
    
    def _move_to_pre_grasp(self):
        """Move to pre-grasp position (above object)."""
        self.get_logger().info('Moving to pre-grasp position...')
        
        arm = self._get_arm()
        # Pre-grasp: same angles but slightly higher
        pre_grasp = self.pick_joint_angles.copy()
        pre_grasp[3] += 0.2  # Elbow up a bit
        
        success = arm.set_joint_positions(
            self.arm_side, pre_grasp, duration=self.approach_duration)
        
        if success:
            self.state = DemoState.OPENING_GRIPPER
        else:
            self.get_logger().error('Failed to reach pre-grasp')
            self.state = DemoState.ERROR
    
    def _open_gripper(self):
        """Open gripper before approach."""
        self.get_logger().info('Opening gripper...')
        arm = self._get_arm()
        arm.open_gripper(self.arm_side)
        self.state = DemoState.APPROACHING
    
    def _approach_object(self):
        """Approach the object (move to grasp position)."""
        self.get_logger().info('Approaching object...')
        arm = self._get_arm()
        
        success = arm.set_joint_positions(
            self.arm_side, self.pick_joint_angles, 
            duration=self.grasp_duration)
        
        if success:
            self.state = DemoState.CLOSING_GRIPPER
        else:
            self.get_logger().error('Failed to approach object')
            self.state = DemoState.ERROR
    
    def _close_gripper(self):
        """Close gripper to grasp object."""
        self.get_logger().info('Closing gripper — grasping object...')
        arm = self._get_arm()
        arm.close_gripper(self.arm_side)
        self.state = DemoState.LIFTING
    
    def _lift_object(self):
        """Lift the grasped object."""
        self.get_logger().info('Lifting object...')
        arm = self._get_arm()
        
        lift_angles = self.pick_joint_angles.copy()
        lift_angles[3] += 0.3  # Elbow up to lift
        lift_angles[1] -= 0.2  # Shoulder back
        
        success = arm.set_joint_positions(
            self.arm_side, lift_angles, duration=2.0)
        
        if success:
            self.state = DemoState.MOVING_TO_PLACE
        else:
            self.state = DemoState.ERROR
    
    def _move_to_place(self):
        """Move to place location."""
        self.get_logger().info('Moving to place location...')
        arm = self._get_arm()
        
        place_angles = self.pick_joint_angles.copy()
        place_angles[0] += 0.5  # Rotate base to side
        place_angles[3] += 0.2  # Keep lifted
        
        success = arm.set_joint_positions(
            self.arm_side, place_angles, duration=3.0)
        
        if success:
            self.state = DemoState.PLACING
        else:
            self.state = DemoState.ERROR
    
    def _place_object(self):
        """Place the object and release."""
        self.get_logger().info('Placing object...')
        arm = self._get_arm()
        arm.open_gripper(self.arm_side)
        self.state = DemoState.COMPLETED


def main(args=None):
    rclpy.init(args=args)
    demo = PickPlaceIntegrated()
    try:
        rclpy.spin(demo)
    except KeyboardInterrupt:
        pass
    finally:
        demo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
