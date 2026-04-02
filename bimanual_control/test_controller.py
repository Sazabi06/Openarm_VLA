#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Bimanual Arm Controller Test Node

Features:
- Test joint command publishing
- Test service calls
- Simulate GUI commands
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool, Trigger
import numpy as np
import time


class TestController(Node):
    """Test Controller Node"""
    
    def __init__(self):
        super().__init__('test_controller')
        
        # Create Publisher
        self.command_pub = self.create_publisher(
            Float64MultiArray, '/gui_joint_command', 10)
        
        # Create Service Client
        self.emergency_client = self.create_client(SetBool, '/emergency_stop')
        self.mode_client = self.create_client(SetBool, '/switch_mode')
        self.status_client = self.create_client(Trigger, '/get_status')
        
        self.get_logger().info("Test controller initialized")
    
    def send_test_command(self, left_pos=None, right_pos=None, 
                          left_gripper=0.0, right_gripper=0.0):
        """Send Test Command"""
        if left_pos is None:
            left_pos = [0.0] * 7
        if right_pos is None:
            right_pos = [0.0] * 7
        
        msg = Float64MultiArray()
        msg.data = list(left_pos) + list(right_pos) + [left_gripper, right_gripper]
        
        self.command_pub.publish(msg)
        self.get_logger().info(f"Test command sent: {msg.data}")
    
    def test_home_position(self):
        """Test Home Position"""
        home_pos = [0.0, 0.5, 0.0, -1.0, 0.0, 0.5, 0.0]
        self.send_test_command(home_pos, home_pos)
    
    def test_wave_motion(self):
        """Test Wave Motion"""
        for i in range(5):
            left_pos = [0.0, 0.5, 0.0, -1.0 + 0.3*np.sin(i), 0.0, 0.5, 0.0]
            right_pos = [0.0, 0.5, 0.0, -1.0 - 0.3*np.sin(i), 0.0, 0.5, 0.0]
            self.send_test_command(left_pos, right_pos)
            time.sleep(1.0)
    
    def test_emergency_stop(self, stop=True):
        """Test Emergency Stop"""
        if self.emergency_client.wait_for_service(timeout_sec=1.0):
            req = SetBool.Request()
            req.data = stop
            future = self.emergency_client.call_async(req)
            self.get_logger().info(f"Emergency stop: {stop}")
        else:
            self.get_logger().error("Emergency service not available")
    
    def test_mode_switch(self, real_mode=True):
        """Test Mode Switch"""
        if self.mode_client.wait_for_service(timeout_sec=1.0):
            req = SetBool.Request()
            req.data = real_mode
            future = self.mode_client.call_async(req)
            self.get_logger().info(f"Mode switch to: {'real' if real_mode else 'simulation'}")
        else:
            self.get_logger().error("Mode service not available")
    
    def get_status(self):
        """Get System Status"""
        if self.status_client.wait_for_service(timeout_sec=1.0):
            req = Trigger.Request()
            future = self.status_client.call_async(req)
            # Wait for response
            rclpy.spin_until_future_complete(self, future)
            if future.result():
                self.get_logger().info(f"Status: {future.result().message}")
            else:
                self.get_logger().error("Failed to get status")
        else:
            self.get_logger().error("Status service not available")


def main():
    """Main Function"""
    rclpy.init()
    
    test = TestController()
    
    print("=" * 50)
    print("Bimanual Arm Controller Test")
    print("=" * 50)
    print("\nAvailable Commands:")
    print("  1 - Send Home Position")
    print("  2 - Test Wave Motion")
    print("  3 - Trigger Emergency Stop")
    print("  4 - Release Emergency Stop")
    print("  5 - Switch to Simulation Mode")
    print("  6 - Switch to Real Mode")
    print("  7 - Get System Status")
    print("  0 - Exit")
    print("=" * 50)
    
    try:
        while rclpy.ok():
            cmd = input("\nEnter config: ").strip()
            
            if cmd == '1':
                test.test_home_position()
            elif cmd == '2':
                test.test_wave_motion()
            elif cmd == '3':
                test.test_emergency_stop(True)
            elif cmd == '4':
                test.test_emergency_stop(False)
            elif cmd == '5':
                test.test_mode_switch(False)
            elif cmd == '6':
                test.test_mode_switch(True)
            elif cmd == '7':
                test.get_status()
            elif cmd == '0':
                break
            else:
                print("Unknown command")
            
            # Process callbacks
            rclpy.spin_once(test, timeout_sec=0.1)
            
    except KeyboardInterrupt:
        print("\nExiting test")
    finally:
        test.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
