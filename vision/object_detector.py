#!/usr/bin/env python3
"""
Object Detection Node for OpenArm
Detects objects in camera feed and publishes 3D positions
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseArray, Pose, Point
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose
from cv_bridge import CvBridge
import cv2
import numpy as np
import tf2_ros
from tf2_geometry_msgs import do_transform_point
from geometry_msgs.msg import PointStamped


class ObjectDetector(Node):
    def __init__(self):
        super().__init__('object_detector')
        
        # Parameters
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('target_classes', ['bottle', 'cup', 'bowl'])
        self.declare_parameter('use_depth', True)
        self.declare_parameter('debug_viz', True)
        
        # Try to load YOLO, fallback to color detection
        self.use_yolo = False
        try:
            from ultralytics import YOLO
            model_path = self.declare_parameter('model_path', 'yolov8n.pt').value
            self.get_logger().info(f'Loading YOLO model: {model_path}')
            self.model = YOLO(model_path)
            self.use_yolo = True
            self.get_logger().info('YOLO model loaded successfully')
        except Exception as e:
            self.get_logger().warn(f'Could not load YOLO: {e}')
            self.get_logger().warn('Falling back to color-based detection')
            self.color_detector = ColorDetector()
        
        # State
        self.bridge = CvBridge()
        self.camera_matrix = None
        self.dist_coeffs = None
        self.latest_depth = None
        self.target_classes = self.get_parameter('target_classes').value
        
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
        
        # Publishers
        self.detection_pub = self.create_publisher(
            Detection2DArray, '/object_detections', 10)
        self.pose_pub = self.create_publisher(
            PoseArray, '/object_poses', 10)
        self.viz_pub = self.create_publisher(
            Image, '/object_detection_viz', 10)
        
        self.get_logger().info('Object Detector Node Started')
    
    def info_callback(self, msg):
        """Store camera calibration"""
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            self.dist_coeffs = np.array(msg.d)
            self.get_logger().info('Camera calibration received')
    
    def depth_callback(self, msg):
        """Store depth image"""
        try:
            self.latest_depth = self.bridge.imgmsg_to_cv2(msg, '16UC1')
        except Exception as e:
            self.get_logger().warn(f'Depth conversion failed: {e}')
    
    def color_callback(self, msg):
        """Process color image"""
        if self.camera_matrix is None:
            return
        
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().warn(f'Image conversion failed: {e}')
            return
        
        # Run detection
        if self.use_yolo:
            detections = self.detect_yolo(cv_image)
        else:
            detections = self.detect_color(cv_image)
        
        # Process detections
        self.process_detections(detections, cv_image, msg.header)
    
    def detect_yolo(self, image):
        """Detect objects using YOLO"""
        results = self.model(image, verbose=False)
        detections = []
        
        for result in results:
            boxes = result.boxes
            for box in boxes:
                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                conf = float(box.conf[0].cpu().numpy())
                cls = int(box.cls[0].cpu().numpy())
                class_name = result.names[cls]
                
                if conf < self.get_parameter('confidence_threshold').value:
                    continue
                
                detections.append({
                    'class': class_name,
                    'confidence': conf,
                    'bbox': [x1, y1, x2, y2],
                    'center': [(x1 + x2) / 2, (y1 + y2) / 2]
                })
        
        return detections
    
    def detect_color(self, image):
        """Detect objects using color"""
        return self.color_detector.detect(image)
    
    def process_detections(self, detections, cv_image, header):
        """Process detections and publish poses"""
        detection_array = Detection2DArray()
        detection_array.header = header
        
        pose_array = PoseArray()
        pose_array.header = header
        pose_array.header.frame_id = 'openarm_body_link0'
        
        viz_image = cv_image.copy()
        
        for det in detections:
            # Get 3D position
            center_x, center_y = int(det['center'][0]), int(det['center'][1])
            position_3d = self.get_3d_position(center_x, center_y)
            
            if position_3d is None:
                continue
            
            # Create detection message
            detection = Detection2D()
            detection.bbox.center.position.x = float(det['center'][0])
            detection.bbox.center.position.y = float(det['center'][1])
            detection.bbox.size_x = float(det['bbox'][2] - det['bbox'][0])
            detection.bbox.size_y = float(det['bbox'][3] - det['bbox'][1])
            
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = det['class']
            hypothesis.hypothesis.score = det['confidence']
            detection.results.append(hypothesis)
            
            detection_array.detections.append(detection)
            
            # Create pose
            pose = Pose()
            pose.position.x = position_3d[0]
            pose.position.y = position_3d[1]
            pose.position.z = position_3d[2]
            pose.orientation.w = 1.0
            pose_array.poses.append(pose)
            
            # Visualization
            if self.get_parameter('debug_viz').value:
                x1, y1, x2, y2 = [int(v) for v in det['bbox']]
                cv2.rectangle(viz_image, (x1, y1), (x2, y2), (0, 255, 0), 2)
                label = f"{det['class']}: {det['confidence']:.2f}"
                cv2.putText(viz_image, label, (x1, y1 - 10),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                
                # Draw center point
                cv2.circle(viz_image, (center_x, center_y), 5, (0, 0, 255), -1)
                
                # Draw 3D position
                pos_text = f"({position_3d[0]:.2f}, {position_3d[1]:.2f}, {position_3d[2]:.2f})"
                cv2.putText(viz_image, pos_text, (x1, y2 + 20),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 0, 0), 1)
        
        # Publish
        if detection_array.detections:
            self.detection_pub.publish(detection_array)
            self.pose_pub.publish(pose_array)
        
        # Publish visualization
        if self.get_parameter('debug_viz').value:
            viz_msg = self.bridge.cv2_to_imgmsg(viz_image, 'bgr8')
            viz_msg.header = header
            self.viz_pub.publish(viz_msg)
    
    def get_3d_position(self, u, v):
        """Get 3D position of pixel (u,v) in robot base frame"""
        if self.latest_depth is None:
            return None
        
        # Check bounds
        h, w = self.latest_depth.shape
        if u < 0 or u >= w or v < 0 or v >= h:
            return None
        
        # Get depth value (convert mm to m)
        depth = self.latest_depth[v, u] / 1000.0
        
        if depth == 0 or np.isnan(depth):
            # Try neighborhood
            neighborhood = self.latest_depth[max(0, v-5):min(h, v+5),
                                            max(0, u-5):min(w, u+5)]
            valid_depths = neighborhood[neighborhood > 0]
            if len(valid_depths) > 0:
                depth = np.median(valid_depths) / 1000.0
            else:
                return None
        
        # Back-project to camera frame
        fx = self.camera_matrix[0, 0]
        fy = self.camera_matrix[1, 1]
        cx = self.camera_matrix[0, 2]
        cy = self.camera_matrix[1, 2]
        
        x_cam = (u - cx) * depth / fx
        y_cam = (v - cy) * depth / fy
        z_cam = depth
        
        # Transform to robot base frame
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
            self.get_logger().warn(f'TF transform failed: {e}', throttle_duration_sec=5.0)
            return None


class ColorDetector:
    """Simple color-based object detector"""
    
    def __init__(self):
        # HSV color ranges
        self.color_ranges = {
            'red': ([0, 100, 100], [10, 255, 255]),
            'green': ([40, 100, 100], [80, 255, 255]),
            'blue': ([100, 100, 100], [140, 255, 255]),
            'yellow': ([20, 100, 100], [40, 255, 255]),
        }
    
    def detect(self, image):
        """Detect colored objects"""
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        detections = []
        
        for color_name, (lower, upper) in self.color_ranges.items():
            lower = np.array(lower)
            upper = np.array(upper)
            
            mask = cv2.inRange(hsv, lower, upper)
            kernel = np.ones((5, 5), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area < 500:
                    continue
                
                x, y, w, h = cv2.boundingRect(cnt)
                
                detections.append({
                    'class': color_name,
                    'confidence': 0.8,
                    'bbox': [x, y, x + w, y + h],
                    'center': [x + w / 2, y + h / 2]
                })
        
        return detections


def main(args=None):
    rclpy.init(args=args)
    
    detector = ObjectDetector()
    
    try:
        rclpy.spin(detector)
    except KeyboardInterrupt:
        pass
    finally:
        detector.destroy_node()
        cv2.destroyAllWindows()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
