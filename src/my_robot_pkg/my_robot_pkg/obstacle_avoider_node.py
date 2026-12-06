import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import json
import math

class ObstacleAvoiderNode(Node):
    def __init__(self):
        super().__init__('obstacle_avoider_node')
        self.subscription = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        self.publisher = self.create_publisher(
            String, '/obstacle_warning', 10)
        self.danger_distance = 0.5
        self.get_logger().info('Obstacle avoider node started!')

    def scan_callback(self, msg):
        n = len(msg.ranges)
        if n == 0:
            return

        def sector_min(start_deg, end_deg):
            i1 = int((start_deg + 180) / 360 * n) % n
            i2 = int((end_deg + 180) / 360 * n) % n
            if i1 <= i2:
                values = msg.ranges[i1:i2]
            else:
                values = msg.ranges[i1:] + msg.ranges[:i2]
            valid = [v for v in values if not math.isinf(v) and not math.isnan(v) and v > 0.05]
            return min(valid) if valid else float('inf')

        front = sector_min(-20, 20)
        left = sector_min(20, 90)
        right = sector_min(-90, -20)

        result = {
            'front': round(front, 2),
            'left': round(left, 2),
            'right': round(right, 2),
            'front_blocked': front < self.danger_distance,
            'left_blocked': left < self.danger_distance,
            'right_blocked': right < self.danger_distance,
        }

        msg_out = String()
        msg_out.data = json.dumps(result)
        self.publisher.publish(msg_out)
        self.get_logger().info(f'Obstacle: {result}')

def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoiderNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
