import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
import math
import tf2_ros
from tf2_geometry_msgs import do_transform_pose

from openarm_msgs.srv import InferGraspPlace
from geometry_msgs.msg import PoseStamped

class VLAPoseBridge(Node):
    """
    Bridge node that intercepts /vla/infer, calls /vla/infer_raw,
    transforms camera_link poses to base_link, applies workspace limits and Z-clamping,
    and returns to orchestrator while publishing topics.
    """
    def __init__(self):
        super().__init__('vla_pose_bridge')
        
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        self.client_cb_group = MutuallyExclusiveCallbackGroup()
        self.srv_cb_group = MutuallyExclusiveCallbackGroup()
        
        self.raw_vla_client = self.create_client(
            InferGraspPlace, '/vla/infer_raw', callback_group=self.client_cb_group)
            
        self.srv = self.create_service(
            InferGraspPlace, '/vla/infer', self.infer_callback, callback_group=self.srv_cb_group)
            
        # Publishers for visualizations/topics
        self.grasp_pub = self.create_publisher(PoseStamped, '/vla/grasp_pose', 10)
        self.place_pub = self.create_publisher(PoseStamped, '/vla/place_pose', 10)
        
        self.DESK_Z = 0.254
        self.WORKSPACE_RADIUS = 0.640
        self.WORKSPACE_Z_MIN = 0.05
        self.WORKSPACE_Z_MAX = 0.65
        
        self.get_logger().info('VLA Pose Bridge initialized.')

    def is_within_workspace(self, pose: PoseStamped) -> tuple[bool, str]:
        r = math.sqrt(pose.pose.position.x**2 + pose.pose.position.y**2)
        if r > self.WORKSPACE_RADIUS:
            return False, f"Radius {r:.3f} > {self.WORKSPACE_RADIUS}"
        height = pose.pose.position.z
        if height < self.WORKSPACE_Z_MIN or height > self.WORKSPACE_Z_MAX:
            return False, f"Z height {height:.3f} outside bounds [{self.WORKSPACE_Z_MIN}, {self.WORKSPACE_Z_MAX}]"
        return True, ""

    def transform_and_clamp(self, pose: PoseStamped, target_frame: str) -> PoseStamped:
        """Transform pose to target_frame and clamp Z to DESK_Z."""
        if pose.header.frame_id == target_frame:
            return pose
            
        try:
            # We use rclpy.time.Time() to get the latest available transform
            transform = self.tf_buffer.lookup_transform(
                target_frame,
                pose.header.frame_id,
                rclpy.time.Time()
            )
            transformed = do_transform_pose(pose.pose, transform)
            
            res_pose = PoseStamped()
            res_pose.header.frame_id = target_frame
            res_pose.header.stamp = self.get_clock().now().to_msg()
            res_pose.pose = transformed
            
            # Clamp Z
            res_pose.pose.position.z = self.DESK_Z
            
            # Simple rotation force downward for grasping (simplified)
            res_pose.pose.orientation.x = 0.0
            res_pose.pose.orientation.y = 1.0
            res_pose.pose.orientation.z = 0.0
            res_pose.pose.orientation.w = 0.0
            
            return res_pose
            
        except tf2_ros.TransformException as e:
            self.get_logger().error(f"Transform failure: {e}")
            return None

    def infer_callback(self, request, response):
        """Handle request from Orchestrator"""
        self.get_logger().info("Intercepting /vla/infer call...")
        
        if not self.raw_vla_client.wait_for_service(timeout_sec=5.0):
            response.success = False
            response.error_message = "Raw VLA service not available."
            return response
            
        # Create request for raw service
        raw_req = InferGraspPlace.Request()
        raw_req.rgb_image = request.rgb_image
        raw_req.task_prompt = request.task_prompt
        
        # Call raw service synchronously since we are in a MultiThreadedExecutor
        future = self.raw_vla_client.call_async(raw_req)
        
        # Block this thread until the response arrives.
        # Since we use MultiThreadedExecutor and a separate callback group for the client,
        # the client response will be processed in another thread.
        import time
        while not future.done():
            time.sleep(0.01)
        
        if future.result() is not None:
            raw_res = future.result()
            
            if not raw_res.success:
                response.success = False
                response.error_message = raw_res.error_message
                return response
                
            self.get_logger().info(f"Received raw poses in {raw_res.grasp_pose.header.frame_id}")
            
            # Transform to base_link
            t_grasp = self.transform_and_clamp(raw_res.grasp_pose, "base_link")
            t_place = self.transform_and_clamp(raw_res.place_pose, "base_link")
            
            if t_grasp is None or t_place is None:
                response.success = False
                response.error_message = "Transform from camera_link to base_link failed."
                return response
                
            # Validate workspace
            valid_g, msg_g = self.is_within_workspace(t_grasp)
            valid_p, msg_p = self.is_within_workspace(t_place)
            
            if not valid_g:
                response.success = False
                response.error_message = f"Grasp pose invalid: {msg_g}"
                return response
                
            if not valid_p:
                response.success = False
                response.error_message = f"Place pose invalid: {msg_p}"
                return response
            
            # Success!
            response.success = True
            response.inference_time_ms = raw_res.inference_time_ms
            response.confidence_score = raw_res.confidence_score
            response.grasp_pose = t_grasp
            response.place_pose = t_place
            
            # Publish to topics
            self.grasp_pub.publish(t_grasp)
            self.place_pub.publish(t_place)
            
            self.get_logger().info("Successfully transformed, validated, and published poses.")
            return response
            
        else:
            response.success = False
            response.error_message = f"Failed to call raw VLA service."
            return response

def main(args=None):
    rclpy.init(args=args)
    node = VLAPoseBridge()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
