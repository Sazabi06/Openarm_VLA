#!/usr/bin/env python3
"""
Simplified Grasp Planner for OpenArm
Generates grasp poses from object detections
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseArray, Point, Quaternion
from std_msgs.msg import String
import numpy as np
from scipy.spatial.transform import Rotation as R


class SimpleGraspPlanner(Node):
    def __init__(self):
        super().__init__('grasp_planner')
        
        # Parameters
        self.declare_parameter('arm', 'left')
        self.declare_parameter('pre_grasp_offset', 0.15)
        self.declare_parameter('lift_offset', 0.10)
        
        self.arm_name = self.get_parameter('arm').value
        
        # Subscribers
        self.object_sub = self.create_subscription(
            PoseArray, '/object_poses', self.object_callback, 10)
        
        # Publishers
        self.grasp_pub = self.create_publisher(
            PoseArray, '/grasp_poses', 10)
        self.status_pub = self.create_publisher(
            String, '/grasp_status', 10)
        
        self.get_logger().info('Grasp Planner Started')
        self.get_logger().info(f'Using {self.arm_name} arm')
    
    def object_callback(self, msg):
        """Receive object poses and generate grasp poses"""
        if len(msg.poses) == 0:
            return
        
        # Get first object
        obj_pose = msg.poses[0]
        obj_pos = np.array([
            obj_pose.position.x,
            obj_pose.position.y,
            obj_pose.position.z
        ])
        
        self.get_logger().info(
            f'Object at: ({obj_pos[0]:.3f}, {obj_pos[1]:.3f}, {obj_pos[2]:.3f})',
            throttle_duration_sec=2.0
        )
        
        # Generate grasp poses
        grasp_poses = self.generate_grasp_poses(obj_pos)
        
        # Publish
        pose_array = PoseArray()
        pose_array.header = msg.header
        pose_array.header.frame_id = 'openarm_body_link0'
        pose_array.poses = grasp_poses
        
        self.grasp_pub.publish(pose_array)
        
        # Publish status
        status = String()
        status.data = f'Generated {len(grasp_poses)} grasp poses'
        self.status_pub.publish(status)
    
    def generate_grasp_poses(self, obj_pos):
        """Generate grasp poses for object"""
        pre_grasp_offset = self.get_parameter('pre_grasp_offset').value
        lift_offset = self.get_parameter('lift_offset').value
        
        poses = []
        
        # Pre-grasp: above object
        pre_grasp = Pose()
        pre_grasp.position.x = obj_pos[0]
        pre_grasp.position.y = obj_pos[1]
        pre_grasp.position.z = obj_pos[2] + pre_grasp_offset
        pre_grasp.orientation = self.get_gripper_orientation()
        poses.append(pre_grasp)
        
        # Grasp: at object
        grasp = Pose()
        grasp.position.x = obj_pos[0]
        grasp.position.y = obj_pos[1]
        grasp.position.z = obj_pos[2]
        grasp.orientation = self.get_gripper_orientation()
        poses.append(grasp)
        
        # Lift: above grasp
        lift = Pose()
        lift.position.x = obj_pos[0]
        lift.position.y = obj_pos[1]
        lift.position.z = obj_pos[2] + lift_offset
        lift.orientation = self.get_gripper_orientation()
        poses.append(lift)
        
        return poses
    
    def get_gripper_orientation(self):
        """Get default gripper orientation (approaching from above)"""
        # Gripper Z points down, X forward, Y left
        rot_matrix = np.array([
            [1, 0, 0],
            [0, -1, 0],
            [0, 0, -1]
        ])
        
        r = R.from_matrix(rot_matrix)
        quat = r.as_quat()
        
        return Quaternion(
            x=quat[0],
            y=quat[1],
            z=quat[2],
            w=quat[3]
        )


def main(args=None):
    rclpy.init(args=args)
    
    planner = SimpleGraspPlanner()
    
    try:
        rclpy.spin(planner)
    except KeyboardInterrupt:
        pass
    finally:
        planner.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
