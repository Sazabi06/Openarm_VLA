#!/usr/bin/env python3
"""
Hand-Eye Calibration for OpenArm
Simplified manual calibration procedure
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
import yaml
import os
from datetime import datetime


class SimpleHandEyeCalibration(Node):
    def __init__(self):
        super().__init__('hand_eye_calibration')
        
        self.tf_broadcaster = StaticTransformBroadcaster(self)
        
        self.get_logger().info('=== Hand-Eye Calibration for OpenArm ===')
        self.get_logger().info('This node helps you calibrate the camera position')
    
    def publish_calibration(self, x, y, z, roll, pitch, yaw):
        """Publish static TF from base to camera"""
        from scipy.spatial.transform import Rotation as R
        
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = 'openarm_body_link0'
        transform.child_frame_id = 'camera_link'
        
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.translation.z = z
        
        # Convert RPY to quaternion
        r = R.from_euler('xyz', [roll, pitch, yaw])
        quat = r.as_quat()
        
        transform.transform.rotation.x = quat[0]
        transform.transform.rotation.y = quat[1]
        transform.transform.rotation.z = quat[2]
        transform.transform.rotation.w = quat[3]
        
        self.tf_broadcaster.sendTransform(transform)
        
        # Save to file
        self.save_calibration(x, y, z, quat)
        
        self.get_logger().info('Calibration published and saved!')
    
    def save_calibration(self, x, y, z, quat):
        """Save calibration to YAML file"""
        config_dir = os.path.expanduser(
            '~/openarm_ws/src/vision_advanced/config')
        os.makedirs(config_dir, exist_ok=True)
        
        filename = os.path.join(config_dir, 'calibration_result.yaml')
        
        data = {
            'calibration': {
                'translation': {
                    'x': float(x),
                    'y': float(y),
                    'z': float(z)
                },
                'rotation': {
                    'x': float(quat[0]),
                    'y': float(quat[1]),
                    'z': float(quat[2]),
                    'w': float(quat[3])
                },
                'method': 'manual',
                'date': datetime.now().isoformat()
            }
        }
        
        with open(filename, 'w') as f:
            yaml.dump(data, f, default_flow_style=False)
        
        self.get_logger().info(f'Calibration saved to: {filename}')


def main(args=None):
    rclpy.init(args=args)
    
    calibrator = SimpleHandEyeCalibration()
    
    print("\n" + "="*60)
    print("  Manual Hand-Eye Calibration")
    print("="*60)
    print("\nMeasure the camera position relative to robot base (openarm_body_link0):")
    print("  - X: Left/Right distance (meters)")
    print("  - Y: Forward/Back distance (meters)")
    print("  - Z: Height above base plate (meters)")
    print("  - Roll/Pitch/Yaw: Euler angles in radians (intrinsic XYZ)")
    print("\nExample values for head-mounted camera:")
    print("  X=0.03, Y=0.01, Z=0.63, Pitch=0.785")
    print("="*60 + "\n")
    
    try:
        # Get user input
        x = float(input("Enter X position (meters) [0.03]: ") or "0.03")
        y = float(input("Enter Y position (meters) [0.01]: ") or "0.01")
        z = float(input("Enter Z position (meters) [0.63]: ") or "0.63")
        roll = float(input("Enter Roll (radians) [0.0]: ") or "0.0")
        pitch = float(input("Enter Pitch (radians) [0.785]: ") or "0.785")
        yaw = float(input("Enter Yaw (radians) [0.0]: ") or "0.0")
        
        calibrator.publish_calibration(x, y, z, roll, pitch, yaw)
        
        print("\n✓ Calibration complete!")
        print(f"Camera position: ({x}, {y}, {z})")
        print(f"Camera orientation: ({roll}, {pitch}, {yaw})")
        print("\nThe calibration has been saved and will be loaded automatically.")
        print("Keep this node running to publish the TF transform.")
        
        rclpy.spin(calibrator)
        
    except KeyboardInterrupt:
        pass
    finally:
        calibrator.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
