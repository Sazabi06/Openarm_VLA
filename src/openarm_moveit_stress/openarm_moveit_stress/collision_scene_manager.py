import rclpy
from moveit.planning import PlanningSceneMonitor
from geometry_msgs.msg import PoseStamped

class CollisionSceneManager:
    """Agent 5 Safety Verified Collision Geometry Initialization"""
    def __init__(self, node):
        self.node = node
        self.planning_scene_monitor = PlanningSceneMonitor(self.node, "robot_description")
        self.planning_scene_monitor.start_state_monitor("/joint_states")
        
    def setup_safety_boundaries(self):
        with self.planning_scene_monitor.read_write() as scene:
            # 1. Desk Box
            # User constraints: Z_base = 0.0m. Desk surface = Z_desk=0.254m.
            # Z center must be 0.127m, so +half_height reaches 0.254m.
            desk_pose = PoseStamped()
            desk_pose.header.frame_id = "base_link"
            desk_pose.pose.position.x = 0.4
            desk_pose.pose.position.y = 0.0
            desk_pose.pose.position.z = 0.127 
            desk_pose.pose.orientation.w = 1.0
            scene.apply_box("desk", desk_pose, size=[1.2, 0.8, 0.254])
            
            # 2. Base Pillar (J1 Center Z = 0.69m)
            pillar_pose = PoseStamped()
            pillar_pose.header.frame_id = "base_link"
            pillar_pose.pose.position.z = 0.345
            pillar_pose.pose.orientation.w = 1.0
            scene.apply_cylinder("center_pillar", pillar_pose, radius=0.06, length=0.69)
            
            # 3. Ground Plane
            ground_pose = PoseStamped()
            ground_pose.header.frame_id = "base_link"
            ground_pose.pose.position.z = -0.01
            ground_pose.pose.orientation.w = 1.0
            scene.apply_box("ground_plane", ground_pose, size=[2.0, 2.0, 0.02])

            self.node.get_logger().info("Collision Geometry exacted to Desk Z=0.254m.")
