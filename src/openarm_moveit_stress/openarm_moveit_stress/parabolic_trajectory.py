import rclpy
from geometry_msgs.msg import PoseStamped
import copy

class ParabolicTrajectoryPlanner:
    """Generates the U-shaped 'approach-hover-transit' motions."""
    def __init__(self, move_group):
        self.move_group = move_group
        self.apex_z = 0.45 
        
        # Scaling parameters
        self.transit_velocity_scaling = 0.5
        self.approach_velocity_scaling = 0.1
        self.approach_acceleration_scaling = 0.1
        
    def plan_inverted_u(self, current_pose: PoseStamped, target_pose: PoseStamped):
        """
        Creates a list of waypoints from A_hover -> Apex -> B_hover 
        and time parameterizes using TOTG (Time Optimal Trajectory Generation).
        """
        waypoints = []
        
        # 1. Starting Hover
        start_hover = copy.deepcopy(current_pose)
        start_hover.pose.position.z = 0.35 
        waypoints.append(start_hover.pose)
        
        # 2. Parabolic Midpoint (Apex)
        midpoint = copy.deepcopy(current_pose)
        midpoint.pose.position.x = (current_pose.pose.position.x + target_pose.pose.position.x) / 2.0
        midpoint.pose.position.y = (current_pose.pose.position.y + target_pose.pose.position.y) / 2.0
        midpoint.pose.position.z = self.apex_z
        waypoints.append(midpoint.pose)

        # 3. Target Hover
        target_hover = copy.deepcopy(target_pose)
        target_hover.pose.position.z = 0.35
        waypoints.append(target_hover.pose)
        
        # Compute cartesian path via MoveIt 2 Python API
        (plan, fraction) = self.move_group.compute_cartesian_path(
            waypoints,   
            0.01,        # eef_step
            0.0          # jump_threshold
        )
        
        return plan, fraction

    def plan_linear_approach(self, current_pose: PoseStamped, desk_z: float = 0.254):
        """
        Plans a direct vertical move down to the desk surface.
        """
        target_pose = copy.deepcopy(current_pose)
        target_pose.pose.position.z = desk_z
        waypoints = [target_pose.pose]
        
        (plan, fraction) = self.move_group.compute_cartesian_path(
            waypoints,
            0.005,       # smaller eef_step for compliant approach
            0.0
        )
        
        return plan, fraction
