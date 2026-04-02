#!/usr/bin/env python3
"""
Simple Pick-Place Demo for OpenArm
Demonstrates vision-based grasping workflow
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseArray
from std_msgs.msg import String


class PickPlaceDemo(Node):
    def __init__(self):
        super().__init__('pick_place_demo')
        
        # State
        self.state = 'WAITING'
        self.object_pose = None
        self.grasp_poses = None
        
        # Subscribers
        self.object_sub = self.create_subscription(
            PoseArray, '/object_poses', self.object_callback, 10)
        self.grasp_sub = self.create_subscription(
            PoseArray, '/grasp_poses', self.grasp_callback, 10)
        
        # Publishers
        self.status_pub = self.create_publisher(
            String, '/demo_status', 10)
        
        # Timer
        self.timer = self.create_timer(2.0, self.timer_callback)
        
        self.get_logger().info('Pick-Place Demo Started')
        self.get_logger().info('Waiting for objects...')
    
    def object_callback(self, msg):
        """Receive object poses"""
        if len(msg.poses) > 0 and self.state == 'WAITING':
            self.object_pose = msg.poses[0]
            self.get_logger().info(
                f'Object detected at: '
                f'({self.object_pose.position.x:.3f}, '
                f'{self.object_pose.position.y:.3f}, '
                f'{self.object_pose.position.z:.3f})'
            )
            self.state = 'OBJECT_DETECTED'
    
    def grasp_callback(self, msg):
        """Receive grasp poses"""
        if len(msg.poses) > 0 and self.state == 'OBJECT_DETECTED':
            self.grasp_poses = msg.poses
            self.get_logger().info(f'Received {len(msg.poses)} grasp poses')
            self.state = 'GRASP_READY'
    
    def timer_callback(self):
        """State machine"""
        status = String()
        
        if self.state == 'WAITING':
            status.data = 'Waiting for object detection...'
        
        elif self.state == 'OBJECT_DETECTED':
            status.data = 'Object detected, waiting for grasp poses...'
        
        elif self.state == 'GRASP_READY':
            status.data = 'Ready to execute pick-place'
            self.get_logger().info('=== PICK-PLACE SEQUENCE READY ===')
            self.get_logger().info('Next steps:')
            self.get_logger().info('1. Move to pre-grasp position')
            self.get_logger().info('2. Open gripper')
            self.get_logger().info('3. Approach object')
            self.get_logger().info('4. Close gripper')
            self.get_logger().info('5. Lift object')
            self.get_logger().info('6. Move to place location')
            self.get_logger().info('7. Open gripper')
            self.get_logger().info('=================================')
            self.state = 'COMPLETED'
        
        elif self.state == 'COMPLETED':
            status.data = 'Pick-place sequence completed'
        
        self.status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    
    demo = PickPlaceDemo()
    
    try:
        rclpy.spin(demo)
    except KeyboardInterrupt:
        pass
    finally:
        demo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
