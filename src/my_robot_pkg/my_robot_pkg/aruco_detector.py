#!/usr/bin/env python3
import math
from collections import deque
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import cv2.aruco as aruco

class ArucoDetector(Node):
    def __init__(self):
        super().__init__('aruco_detector')
        self.bridge = CvBridge()
        self.dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
        self.params = aruco.DetectorParameters()
        self.params.minMarkerPerimeterRate = 0.01
        self.params.adaptiveThreshWinSizeMin = 3
        self.params.adaptiveThreshWinSizeMax = 53
        self.params.adaptiveThreshWinSizeStep = 4
        self.detector = aruco.ArucoDetector(self.dictionary, self.params)
        self.sub = self.create_subscription(
            Image, '/overhead_camera/image_raw', self.callback, 10)

        # posisi mouse saat ini, di-update via callback OpenCV
        self.mouse_x = 0
        self.mouse_y = 0
        self.last_frame = None

        # trail lintasan tiap marker id -> deque of (x,y)
        self.trails = {}
        self.trail_len = 100

        cv2.namedWindow('ArUco Detection', cv2.WINDOW_NORMAL)
        cv2.setMouseCallback('ArUco Detection', self.on_mouse)

        self.get_logger().info('Aruco Detector started, tekan Q untuk keluar')

    def on_mouse(self, event, x, y, flags, param):
        self.mouse_x = x
        self.mouse_y = y

    def callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().warn(f'Frame error: {e}')
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, rejected = self.detector.detectMarkers(gray)

        if ids is not None:
            aruco.drawDetectedMarkers(frame, corners, ids)
            for i, marker_id in enumerate(ids.flatten()):
                mid = int(marker_id)
                c = corners[i][0]
                cx = int(c[:, 0].mean())
                cy = int(c[:, 1].mean())

                dx = c[1][0] - c[0][0]
                dy = c[1][1] - c[0][1]
                angle_deg = math.degrees(math.atan2(dy, dx))

                # update trail
                if mid not in self.trails:
                    self.trails[mid] = deque(maxlen=self.trail_len)
                self.trails[mid].append((cx, cy))

                cv2.circle(frame, (cx, cy), 5, (0, 0, 255), -1)
                axis_len = 40
                ax = int(cx + axis_len * math.cos(math.radians(angle_deg)))
                ay = int(cy + axis_len * math.sin(math.radians(angle_deg)))
                cv2.arrowedLine(frame, (cx, cy), (ax, ay), (0, 0, 255), 2, tipLength=0.3)
                ax2 = int(cx - axis_len * math.sin(math.radians(angle_deg)))
                ay2 = int(cy + axis_len * math.cos(math.radians(angle_deg)))
                cv2.arrowedLine(frame, (cx, cy), (ax2, ay2), (0, 255, 0), 2, tipLength=0.3)

                label = f'ID:{marker_id} px:({cx},{cy}) ang:{angle_deg:.1f}'
                cv2.putText(frame, label, (cx - 60, cy - 25),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)

                self.get_logger().info(
                    f'Marker ID {marker_id} @ pixel ({cx},{cy}) angle={angle_deg:.1f}deg')
        else:
            cv2.putText(frame, 'No marker detected', (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        # gambar semua trail sebagai polyline hijau, kayak Image 1
        for mid, pts in self.trails.items():
            if len(pts) >= 2:
                pts_arr = list(pts)
                for j in range(1, len(pts_arr)):
                    cv2.line(frame, pts_arr[j - 1], pts_arr[j], (0, 255, 0), 1)

        self.last_frame = frame

        # status bar bawah kiri, ikut posisi mouse, format mirip Gazebo
        h, w = frame.shape[:2]
        mx, my = self.mouse_x, self.mouse_y
        if 0 <= mx < w and 0 <= my < h:
            b, g, r = frame[my, mx].tolist()
        else:
            b, g, r = 0, 0, 0

        bar_h = 30
        canvas = cv2.copyMakeBorder(frame, 0, bar_h, 0, 0,
                                     cv2.BORDER_CONSTANT, value=(255, 255, 255))
        text = f'(x={mx}, y={my}) ~ R:{r} G:{g} B:{b}'
        cv2.putText(canvas, text, (10, h + 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)

        cv2.imshow('ArUco Detection', canvas)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            cv2.destroyAllWindows()
            rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetector()
    rclpy.spin(node)
    node.destroy_node()

if __name__ == '__main__':
    main()
