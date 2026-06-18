import rclpy
from rclpy.node import Node
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped

class CameraTFPublisher(Node):
    def __init__(self):
        super().__init__('camera_tf_publisher')
        
        # Declare parameters for camera extrinsics
        self.declare_parameter('x', 0.08)
        self.declare_parameter('y', 0.00)
        self.declare_parameter('z', 0.63)
        self.declare_parameter('qx', 0.0)
        self.declare_parameter('qy', -0.3826834)
        self.declare_parameter('qz', 0.0)
        self.declare_parameter('qw', 0.9238795)

        self.tf_broadcaster = StaticTransformBroadcaster(self)

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_link'
        t.child_frame_id = 'camera_link'

        t.transform.translation.x = self.get_parameter('x').value
        t.transform.translation.y = self.get_parameter('y').value
        t.transform.translation.z = self.get_parameter('z').value
        
        t.transform.rotation.x = self.get_parameter('qx').value
        t.transform.rotation.y = self.get_parameter('qy').value
        t.transform.rotation.z = self.get_parameter('qz').value
        t.transform.rotation.w = self.get_parameter('qw').value

        self.tf_broadcaster.sendTransform(t)
        self.get_logger().info('RealSense D435i Static TF (Z=0.63m) Broadcasted')

def main(args=None):
    rclpy.init(args=args)
    node = CameraTFPublisher()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
