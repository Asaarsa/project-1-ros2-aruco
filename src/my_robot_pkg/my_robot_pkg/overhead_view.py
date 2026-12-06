#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2

class OverheadView(Node):
    def __init__(self):
        super().__init__('overhead_view')
        self.bridge = CvBridge()
        self.sub = self.create_subscription(
            Image, '/overhead_camera/image_raw', self.callback, 10)
        cv2.namedWindow('Overhead Camera', cv2.WINDOW_NORMAL)
        self.get_logger().info('Overhead View started, tekan Q untuk keluar')

    def callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().warn(f'Frame convert error: {e}')
            return
        cv2.imshow('Overhead Camera', frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            cv2.destroyAllWindows()
            rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = OverheadView()
    rclpy.spin(node)
    node.destroy_node()

if __name__ == '__main__':
    main()
