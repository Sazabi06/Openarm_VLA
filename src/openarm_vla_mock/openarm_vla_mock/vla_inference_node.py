import rclpy
from rclpy.node import Node
import time
import random

from openarm_msgs.srv import InferGraspPlace
from geometry_msgs.msg import PoseStamped

class MockVLAInferenceServer(Node):
    """
    Mock Server implementing Pi0.5 endpoint behavior.
    """
    def __init__(self):
        super().__init__('vla_mock_server')
        self.srv = self.create_service(InferGraspPlace, '/vla/infer_raw', self.infer_callback)
        self.get_logger().info('Pi0.5 Mock VLA Service Ready.')

    def infer_callback(self, request, response):
        self.get_logger().info(f'Received Vision prompt: {request.task_prompt}')
        
        # Simulate neural network latency
        time.sleep(0.2) 
        
        response.success = True
        response.inference_time_ms = 200.0
        response.confidence_score = random.uniform(0.85, 0.98) # Added confidence score
        
        # Output strictly in camera_link frame
        response.grasp_pose = PoseStamped()
        response.grasp_pose.header.frame_id = "camera_link"
        response.grasp_pose.pose.position.x = random.uniform(-0.15, 0.15)
        response.grasp_pose.pose.position.y = random.uniform(-0.1, 0.1)
        response.grasp_pose.pose.position.z = random.uniform(0.3, 0.5) 

        # Orientation in camera frame
        response.grasp_pose.pose.orientation.x = 0.0
        response.grasp_pose.pose.orientation.y = 0.0
        response.grasp_pose.pose.orientation.z = 0.0
        response.grasp_pose.pose.orientation.w = 1.0

        response.place_pose = PoseStamped()
        response.place_pose.header.frame_id = "camera_link"
        response.place_pose.pose.position.x = response.grasp_pose.pose.position.x + 0.1
        response.place_pose.pose.position.y = response.grasp_pose.pose.position.y
        response.place_pose.pose.position.z = response.grasp_pose.pose.position.z
        response.place_pose.pose.orientation = response.grasp_pose.pose.orientation

        self.get_logger().info(f'Mock outputting Grasp in camera_link: X={response.grasp_pose.pose.position.x:.2f}')
        return response

def main(args=None):
    rclpy.init(args=args)
    vla_srv = MockVLAInferenceServer()
    rclpy.spin(vla_srv)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
