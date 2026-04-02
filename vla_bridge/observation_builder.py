#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
OpenArm VLA Bridge — Observation Builder
Issue #11: VLA observation space standardization

Builds observation dictionaries conforming to LeRobot/OpenPI format.
Synchronizes camera images with joint states for VLA model input.

Reuses logic from:
  - vision/object_detector.py (image acquisition, depth processing, TF transforms)
  - camera_config.yaml (RealSense parameters)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState, CameraInfo
from cv_bridge import CvBridge
import numpy as np
import threading
from typing import Dict, Optional

# Optional: message_filters for synchronized callbacks
try:
    import message_filters
    HAS_MESSAGE_FILTERS = True
except ImportError:
    HAS_MESSAGE_FILTERS = False


class ObservationBuilder(Node):
    """
    Builds VLA-compatible observation dictionaries.
    
    Output format (matches LeRobot/OpenPI):
        {
            'images': {
                'head_camera': np.ndarray (H, W, 3),   # RGB uint8
            },
            'depth': {
                'head_camera': np.ndarray (H, W),       # float32 meters
            },
            'state': np.ndarray (N,),                   # joint angles + gripper
            'state_dict': {
                'left_q':       np.ndarray (7,),
                'right_q':      np.ndarray (7,),
                'left_gripper': float,
                'right_gripper': float,
            }
        }
    """
    
    # Joint names (must match ArmInterface)
    LEFT_JOINTS = [
        "openarm_left_joint1", "openarm_left_joint2", "openarm_left_joint3",
        "openarm_left_joint4", "openarm_left_joint5", "openarm_left_joint6",
        "openarm_left_joint7"
    ]
    RIGHT_JOINTS = [
        "openarm_right_joint1", "openarm_right_joint2", "openarm_right_joint3",
        "openarm_right_joint4", "openarm_right_joint5", "openarm_right_joint6",
        "openarm_right_joint7"
    ]
    LEFT_GRIPPER = "openarm_left_finger_joint1"
    RIGHT_GRIPPER = "openarm_right_finger_joint1"
    
    def __init__(self, node_name: str = 'observation_builder'):
        super().__init__(node_name)
        
        # Parameters
        self.declare_parameter('image_width', 640)
        self.declare_parameter('image_height', 480)
        self.declare_parameter('sync_slop', 0.05)  # seconds tolerance for sync
        
        self.bridge = CvBridge()
        self._lock = threading.Lock()
        
        # Latest data buffers
        self._latest_rgb: Optional[np.ndarray] = None
        self._latest_depth: Optional[np.ndarray] = None
        self._latest_joint_state: Dict[str, float] = {}
        self._camera_info: Optional[CameraInfo] = None
        
        # --- Setup subscribers ---
        if HAS_MESSAGE_FILTERS:
            # Synchronized subscribers for temporal alignment
            self._rgb_sub = message_filters.Subscriber(
                self, Image, '/camera/color/image_raw')
            self._depth_sub = message_filters.Subscriber(
                self, Image, '/camera/aligned_depth_to_color/image_raw')
            
            sync = message_filters.ApproximateTimeSynchronizer(
                [self._rgb_sub, self._depth_sub],
                queue_size=10,
                slop=self.get_parameter('sync_slop').value)
            sync.registerCallback(self._synced_image_callback)
            
            self.get_logger().info("Using synchronized image subscribers")
        else:
            # Fallback: independent subscribers
            self.create_subscription(
                Image, '/camera/color/image_raw',
                self._rgb_callback, 10)
            self.create_subscription(
                Image, '/camera/aligned_depth_to_color/image_raw',
                self._depth_callback, 10)
            
            self.get_logger().warn(
                "message_filters not available, using unsynchronized subscribers")
        
        # Joint state subscriber (always independent)
        self.create_subscription(
            JointState, '/joint_states',
            self._joint_state_callback, 10)
        
        # Camera info (for intrinsics)
        self.create_subscription(
            CameraInfo, '/camera/color/camera_info',
            self._camera_info_callback, 10)
        
        self.get_logger().info("ObservationBuilder initialized")
    
    # ==================== Public API ====================
    
    def get_observation(self) -> Optional[Dict]:
        """
        Build and return the current observation dictionary.
        
        Returns:
            Observation dict, or None if data is not yet available.
        """
        with self._lock:
            if self._latest_rgb is None:
                return None
            
            # Build state vector: [left_q(7), right_q(7), left_grip(1), right_grip(1)]
            left_q = np.array([
                self._latest_joint_state.get(j, 0.0) for j in self.LEFT_JOINTS])
            right_q = np.array([
                self._latest_joint_state.get(j, 0.0) for j in self.RIGHT_JOINTS])
            left_grip = self._latest_joint_state.get(self.LEFT_GRIPPER, 0.0)
            right_grip = self._latest_joint_state.get(self.RIGHT_GRIPPER, 0.0)
            
            state = np.concatenate([left_q, right_q, [left_grip, right_grip]])
            
            obs = {
                'images': {
                    'head_camera': self._latest_rgb.copy(),
                },
                'state': state,
                'state_dict': {
                    'left_q': left_q,
                    'right_q': right_q,
                    'left_gripper': left_grip,
                    'right_gripper': right_grip,
                },
            }
            
            if self._latest_depth is not None:
                obs['depth'] = {
                    'head_camera': self._latest_depth.copy(),
                }
            
            return obs
    
    def get_state_dim(self) -> int:
        """Return dimension of state vector (7+7+1+1 = 16)."""
        return 16
    
    # ==================== Internal Callbacks ====================
    
    def _synced_image_callback(self, rgb_msg: Image, depth_msg: Image):
        """Handle synchronized RGB + depth images."""
        with self._lock:
            self._latest_rgb = self.bridge.imgmsg_to_cv2(rgb_msg, 'rgb8')
            self._latest_depth = self.bridge.imgmsg_to_cv2(
                depth_msg, '16UC1').astype(np.float32) / 1000.0  # mm -> meters
    
    def _rgb_callback(self, msg: Image):
        """Handle RGB image (unsynchronized fallback)."""
        with self._lock:
            self._latest_rgb = self.bridge.imgmsg_to_cv2(msg, 'rgb8')
    
    def _depth_callback(self, msg: Image):
        """Handle depth image (unsynchronized fallback)."""
        with self._lock:
            self._latest_depth = self.bridge.imgmsg_to_cv2(
                msg, '16UC1').astype(np.float32) / 1000.0
    
    def _joint_state_callback(self, msg: JointState):
        """Update joint state buffer."""
        with self._lock:
            for i, name in enumerate(msg.name):
                if i < len(msg.position):
                    self._latest_joint_state[name] = msg.position[i]
    
    def _camera_info_callback(self, msg: CameraInfo):
        """Store camera intrinsics."""
        if self._camera_info is None:
            self._camera_info = msg
            self.get_logger().info("Camera intrinsics received")


def main(args=None):
    rclpy.init(args=args)
    builder = ObservationBuilder()
    try:
        rclpy.spin(builder)
    except KeyboardInterrupt:
        pass
    finally:
        builder.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
