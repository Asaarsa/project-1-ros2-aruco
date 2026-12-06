import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import math

class SensorNode(Node):
    def __init__(self):
        super().__init__('sensor_node')
        self.publisher = self.create_publisher(
            LaserScan, 'scan', 10)
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.get_logger().info('Sensor node started!')

    def timer_callback(self):
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'laser_frame'
        msg.angle_min = -math.pi
        msg.angle_max = math.pi
        msg.angle_increment = math.pi / 180.0
        msg.range_min = 0.1
        msg.range_max = 10.0
        msg.ranges = [1.0] * 360
        self.publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = SensorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
