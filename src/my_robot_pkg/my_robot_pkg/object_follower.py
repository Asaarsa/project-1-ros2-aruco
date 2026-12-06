#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import numpy as np


class ObjectFollower(Node):
    def __init__(self):
        super().__init__('object_follower')
        self.bridge = CvBridge()
        self.min_front_dist = float('inf')
        self.right_dist = float('inf')
        self.prev_right_dist = float('inf')
        self.gap_cross_until = 0.0

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.target_x = 1.15
        self.target_y = 0.93

        self.mode = 'SCANNING'
        self.scan_start = self.get_clock().now().nanoseconds / 1e9
        self.scan_timeout = 16.0

        self.state = 'NORMAL'
        self.escape_start = None
        self.escape_reverse_duration = 0.6
        self.escape_turn_duration = 1.2
        self.obstacle_threshold = 0.5

        self.wall_target_dist = 0.5
        self.wall_kp = 0.6
        self.wall_base_speed = 0.15

        self.sub_cam = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10)
        self.sub_scan = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        self.sub_odom = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.get_logger().info('Object Follower + SCANNING + Wall-Following started!')

    def odom_callback(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

    def scan_callback(self, msg):
        ranges = msg.ranges
        n = len(ranges)

        cone = n // 18
        front = ranges[:cone] + ranges[-cone:]
        valid_front = [r for r in front if not (r == float('inf') or r != r) and r > 0.12]
        self.min_front_dist = min(valid_front) if valid_front else float('inf')

        right_center = n // 4
        half = n // 24
        right = ranges[right_center - half: right_center + half]
        valid_right = [r for r in right if not (r == float('inf') or r != r) and r > 0.2]
        self.right_dist = min(valid_right) if valid_right else float('inf')

    def image_callback(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        twist = Twist()

        if self.state == 'ESCAPING':
            elapsed = now - self.escape_start
            if elapsed < self.escape_reverse_duration:
                twist.linear.x = -0.15
                twist.angular.z = 0.0
                self.get_logger().warn(f'ESCAPING: pure reverse, t={elapsed:.2f}s')
            elif elapsed < self.escape_reverse_duration + self.escape_turn_duration:
                twist.linear.x = -0.05
                twist.angular.z = 0.6
                self.get_logger().warn(f'ESCAPING: turning, t={elapsed:.2f}s')
            else:
                self.state = 'NORMAL'
                self.get_logger().info('ESCAPING done -> NORMAL')
                self.pub.publish(Twist())
                return
            self.pub.publish(twist)
            return

        if self.min_front_dist < self.obstacle_threshold:
            self.state = 'ESCAPING'
            self.escape_start = now
            self.get_logger().warn(
                f'Obstacle! dist={self.min_front_dist:.2f}m -> ESCAPING')
            twist.linear.x = -0.15
            twist.angular.z = 0.0
            self.pub.publish(twist)
            return

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().warn(f'Frame conversion failed: {e}')
            return

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array([100, 100, 50]), np.array([130, 255, 255]))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if contours:
            largest = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largest)
            if area > 500:
                M = cv2.moments(largest)
                if M['m00'] > 0:
                    cx = int(M['m10'] / M['m00'])
                    width = frame.shape[1]
                    error = cx - width // 2
                    target_area = 15000
                    if area < target_area:
                        twist.linear.x = 0.2
                        state_label = 'APPROACHING'
                    elif area > target_area * 1.5:
                        twist.linear.x = -0.15
                        state_label = 'BACKING_UP'
                    else:
                        twist.linear.x = 0.0
                        state_label = 'HOLDING'
                    twist.angular.z = -float(error) / (width / 2) * 0.8
                    self.get_logger().info(
                        f'{state_label} area={int(area)}, dist={self.min_front_dist:.2f}m, '
                        f'lin.x={twist.linear.x:.2f}, ang.z={twist.angular.z:.2f}')
                    self.pub.publish(twist)
                    return

        if self.mode == 'SCANNING':
            elapsed_scan = now - self.scan_start
            if elapsed_scan < self.scan_timeout:
                twist.linear.x = 0.0
                twist.angular.z = 0.4
                self.get_logger().info(
                    f'SCANNING: rotate cari target, t={elapsed_scan:.1f}s/{self.scan_timeout:.0f}s')
                self.pub.publish(twist)
                return
            else:
                self.mode = 'NORMAL'
                self.get_logger().info('SCANNING timeout -> NORMAL (wall-follow/explore)')

        if (self.right_dist - self.prev_right_dist > 0.8) and (now > self.gap_cross_until):
            self.gap_cross_until = now + 1.0
            self.get_logger().info('Gap terdeteksi -> commit lurus 1.0s')
        self.prev_right_dist = self.right_dist

        if now < self.gap_cross_until:
            twist.linear.x = 0.15
            twist.angular.z = 0.0
            self.get_logger().info(f'CrossingGap: front={self.min_front_dist:.2f}m')
            self.pub.publish(twist)
            return

        dy = self.target_y - self.robot_y
        dx = self.target_x - self.robot_x
        bias = 0.0
        if dx > 0.3:
            bias += 0.2
        elif dx < -0.3:
            bias -= 0.2
        if dy > 0.3:
            bias += 0.1
        elif dy < -0.3:
            bias -= 0.1

        if self.right_dist == float('inf'):
            twist.linear.x = self.wall_base_speed
            twist.angular.z = -0.4 + bias
            self.get_logger().info(
                f'WallFollow: no wall, front={self.min_front_dist:.2f}m, bias={bias:.2f}')
        else:
            error = self.right_dist - self.wall_target_dist
            twist.linear.x = self.wall_base_speed
            twist.angular.z = -self.wall_kp * error + bias
            twist.angular.z = max(min(twist.angular.z, 0.6), -0.6)
            self.get_logger().info(
                f'WallFollow: right={self.right_dist:.2f}m, front={self.min_front_dist:.2f}m, '
                f'ang.z={twist.angular.z:.2f}, bias={bias:.2f}, '
                f'pos=({self.robot_x:.2f},{self.robot_y:.2f})')

        self.pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(ObjectFollower())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
