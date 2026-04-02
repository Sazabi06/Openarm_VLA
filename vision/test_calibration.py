#!/usr/bin/env python3
"""
Test hand-eye calibration by clicking on points in image
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
import cv2
import numpy as np
import tf2_ros
from tf2_geometry_msgs import do_transform_point


class CalibrationTester(Node):
    def __init__(self):
        super().__init__('calibration_tester')
        
        self.bridge = CvBridge()
        self.camera_matrix = None
        self.latest_depth = None
        
        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # Subscribers
        self.color_sub = self.create_subscription(
            Image, '/camera/color/image_raw', self.color_callback, 10)
        self.depth_sub = self.create_subscription(
            Image, '/camera/aligned_depth_to_color/image_raw', self.depth_callback, 10)
        self.info_sub = self.create_subscription(
            CameraInfo, '/camera/color/camera_info', self.info_callback, 10)
        
        self.get_logger().info('Calibration Tester Started')
        self.get_logger().info('Click on image to get 3D position in robot frame')
    
    def info_callback(self, msg):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            self.get_logger().info('Camera info received')
    
    def depth_callback(self, msg):
        try:
            self.latest_depth = self.bridge.imgmsg_to_cv2(msg, '16UC1')
        except Exception as e:
            self.get_logger().warn(f'Depth conversion failed: {e}')
    
    def color_callback(self, msg):
        if self.camera_matrix is None:
            return
        
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            return
        
        # Show image
        cv2.imshow('Click to test calibration', cv_image)
        cv2.setMouseCallback('Click to test calibration', self.mouse_callback, cv_image)
        cv2.waitKey(1)
    
    def mouse_callback(self, event, x, y, flags, image):
        if event == cv2.EVENT_LBUTTONDOWN:
            self.get_logger().info(f'Clicked at pixel: ({x}, {y})')
            
            if self.latest_depth is None:
                self.get_logger().warn('No depth image available')
                return
            
            # Get 3D position
            pos_3d = self.get_3d_position(x, y)
            
            if pos_3d is not None:
                self.get_logger().info(
                    f'3D position in robot frame: '
                    f'({pos_3d[0]:.3f}, {pos_3d[1]:.3f}, {pos_3d[2]:.3f})'
                )
                
                # Draw on image
                cv2.circle(image, (x, y), 5, (0, 0, 255), -1)
                text = f"({pos_3d[0]:.2f}, {pos_3d[1]:.2f}, {pos_3d[2]:.2f})"
                cv2.putText(image, text, (x + 10, y),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                cv2.imshow('Click to test calibration', image)
            else:
                self.get_logger().warn('Could not get 3D position')
    
    def get_3d_position(self, u, v):
        """Get 3D position in robot base frame"""
        if self.latest_depth is None:
            return None
        
        h, w = self.latest_depth.shape
        if u < 0 or u >= w or v < 0 or v >= h:
            return None
        
        depth = self.latest_depth[v, u] / 1000.0
        
        if depth == 0:
            neighborhood = self.latest_depth[max(0, v-5):min(h, v+5),
                                            max(0, u-5):min(w, u+5)]
            valid_depths = neighborhood[neighborhood > 0]
            if len(valid_depths) > 0:
                depth = np.median(valid_depths) / 1000.0
            else:
                return None
        
        fx = self.camera_matrix[0, 0]
        fy = self.camera_matrix[1, 1]
        cx = self.camera_matrix[0, 2]
        cy = self.camera_matrix[1, 2]
        
        x_cam = (u - cx) * depth / fx
        y_cam = (v - cy) * depth / fy
        z_cam = depth
        
        try:
            transform = self.tf_buffer.lookup_transform(
                'openarm_body_link0',
                'camera_color_optical_frame',
                rclpy.time.Time())
            
            point_cam = PointStamped()
            point_cam.header.frame_id = 'camera_color_optical_frame'
            point_cam.point.x = x_cam
            point_cam.point.y = y_cam
            point_cam.point.z = z_cam
            
            point_base = do_transform_point(point_cam, transform)
            
            return np.array([
                point_base.point.x,
                point_base.point.y,
                point_base.point.z
            ])
            
        except Exception as e:
            self.get_logger().warn(f'TF failed: {e}')
            return None


def main(args=None):
    rclpy.init(args=args)
    
    tester = CalibrationTester()
    
    try:
        rclpy.spin(tester)
    except KeyboardInterrupt:
        pass
    finally:
        tester.destroy_node()
        cv2.destroyAllWindows()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
