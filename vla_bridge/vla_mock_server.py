#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
OpenArm VLA Bridge — Mock VLA Inference Server
Issue #13: VLA mock for end-to-end testing

Generates sinusoidal joint motions simulating VLA model output.
Runs as a ROS 2 node publishing actions at configurable frequency.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import numpy as np
import time


class VLAMockServer(Node):
    """
    Mock VLA inference server for testing the full pipeline
    without a real VLA model.
    
    Publishes action commands to /vla_action at a configurable rate.
    """
    
    def __init__(self):
        super().__init__('vla_mock_server')
        
        # Parameters
        self.declare_parameter('frequency', 10.0)    # Hz
        self.declare_parameter('amplitude', 0.3)      # rad
        self.declare_parameter('action_mode', 'sine')  # 'sine', 'home', 'random'
        
        freq = self.get_parameter('frequency').value
        self.amplitude = self.get_parameter('amplitude').value
        self.action_mode = self.get_parameter('action_mode').value
        
        # Publisher
        self.action_pub = self.create_publisher(
            Float64MultiArray, '/vla_action', 10)
        
        # Timer
        self.timer = self.create_timer(1.0 / freq, self.publish_action)
        self.step = 0
        
        # Home position
        self.home = np.array([0.0, 0.5, 0.0, -1.0, 0.0, 0.5, 0.0])
        
        self.get_logger().info(
            f"VLA Mock Server started: mode={self.action_mode}, "
            f"freq={freq}Hz, amplitude={self.amplitude}rad")
    
    def publish_action(self):
        """Generate and publish mock VLA action."""
        t = self.step * 0.1  # Time parameter
        
        if self.action_mode == 'sine':
            # Sinusoidal motion around home position
            offset = self.amplitude * np.sin(
                np.array([0.5, 0.7, 1.0, 0.8, 1.2, 0.6, 0.9]) * t)
            left_q = self.home + offset
            right_q = self.home - offset  # Mirror motion
            left_grip = 0.022 + 0.022 * np.sin(t * 0.3)   # Open/close cycle
            right_grip = 0.022 - 0.022 * np.sin(t * 0.3)
            
        elif self.action_mode == 'home':
            # Always return to home
            left_q = self.home.copy()
            right_q = self.home.copy()
            left_grip = 0.044  # Open
            right_grip = 0.044
            
        elif self.action_mode == 'random':
            # Small random perturbations around home
            left_q = self.home + np.random.randn(7) * 0.05
            right_q = self.home + np.random.randn(7) * 0.05
            left_grip = np.random.uniform(0.0, 0.044)
            right_grip = np.random.uniform(0.0, 0.044)
        else:
            left_q = self.home.copy()
            right_q = self.home.copy()
            left_grip = 0.0
            right_grip = 0.0
        
        # Publish as Float64MultiArray: [left_q(7), right_q(7), left_grip, right_grip]
        msg = Float64MultiArray()
        msg.data = list(left_q) + list(right_q) + [float(left_grip), float(right_grip)]
        self.action_pub.publish(msg)
        
        if self.step % 50 == 0:
            self.get_logger().info(
                f"Step {self.step}: L_q={left_q[:3].round(2)}... "
                f"R_q={right_q[:3].round(2)}...")
        
        self.step += 1


def main(args=None):
    rclpy.init(args=args)
    server = VLAMockServer()
    try:
        rclpy.spin(server)
    except KeyboardInterrupt:
        pass
    finally:
        server.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
