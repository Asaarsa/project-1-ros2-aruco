#!/usr/bin/env python3
# ikuti_rute.py
# Membuat robot mengikuti rute di config/rute_lintasan.json (metode pure pursuit).
# Posisi robot = posisi start + odometri (/odom dimulai dari 0,0).
import json
import math
import os

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def normalisasi(a):
    return math.atan2(math.sin(a), math.cos(a))


class IkutiRute(Node):
    def __init__(self):
        super().__init__('ikuti_rute')
        self.declare_parameter(
            'file_rute',
            os.path.expanduser(
                '~/Downloads/ros2_ws/src/my_robot_pkg/config/rute_lintasan.json'))
        self.declare_parameter('kecepatan', 0.10)     # m/s
        self.declare_parameter('lookahead', 0.10)     # m
        self.declare_parameter('omega_maks', 2.5)     # rad/s

        with open(self.get_parameter('file_rute').value) as f:
            data = json.load(f)
        self.sx = data['start']['x']
        self.sy = data['start']['y']
        self.syaw = data['start']['yaw']              # arah hadap saat muncul
        titik = [tuple(p) for p in data['titik']]
        if data.get('tutup', False):
            self.path = titik + [titik[0]]            # rute berupa loop tertutup
        else:
            self.path = titik                         # rute berhenti di ujung

        self.v_maks = self.get_parameter('kecepatan').value
        self.lookahead = self.get_parameter('lookahead').value
        self.omega_maks = self.get_parameter('omega_maks').value

        self.idx = 0
        self.ada_odom = False
        self.selesai = False
        self.ox = self.oy = self.oyaw = 0.0
        self.hitung_log = 0

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.cb_odom, 10)
        self.create_timer(0.05, self.kontrol)
        self.get_logger().info(
            'Rute dimuat: %d titik. Menunggu odometri...' % len(self.path))

    def cb_odom(self, msg):
        self.ox = msg.pose.pose.position.x
        self.oy = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.oyaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                               1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.ada_odom = True

    def pose_dunia(self):
        c, s = math.cos(self.syaw), math.sin(self.syaw)
        x = self.sx + c * self.ox - s * self.oy
        y = self.sy + s * self.ox + c * self.oy
        return x, y, normalisasi(self.syaw + self.oyaw)

    def kirim(self, v, w):
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.pub.publish(t)

    def kontrol(self):
        if not self.ada_odom or self.selesai:
            return
        x, y, yaw = self.pose_dunia()
        n = len(self.path)

        # titik rute terdekat (hanya mencari ke depan)
        batas = min(n - 1, self.idx + 25)
        terbaik, jarak_min = self.idx, float('inf')
        for i in range(self.idx, batas + 1):
            d = math.hypot(self.path[i][0] - x, self.path[i][1] - y)
            if d < jarak_min:
                jarak_min, terbaik = d, i
        self.idx = terbaik

        # selesai: sudah di ujung rute
        akhir = self.path[-1]
        if self.idx >= n - 3 and math.hypot(akhir[0] - x, akhir[1] - y) < 0.04:
            self.kirim(0.0, 0.0)
            self.selesai = True
            self.get_logger().info('Selesai: robot sampai di ujung rute.')
            return

        # titik tujuan sejauh lookahead di depan
        j, acc = self.idx, 0.0
        while j < n - 1 and acc < self.lookahead:
            acc += math.hypot(self.path[j + 1][0] - self.path[j][0],
                              self.path[j + 1][1] - self.path[j][1])
            j += 1
        tx, ty = self.path[j]
        alpha = normalisasi(math.atan2(ty - y, tx - x) - yaw)
        ld = max(math.hypot(tx - x, ty - y), 0.03)

        v = self.v_maks * max(0.3, 1.0 - abs(alpha) / 1.0)
        w = 2.0 * v * math.sin(alpha) / ld
        w = max(-self.omega_maks, min(self.omega_maks, w))
        self.kirim(v, w)

        self.hitung_log += 1
        if self.hitung_log % 40 == 0:       # sekitar tiap 2 detik
            self.get_logger().info(
                'titik %d/%d  posisi x=%.3f y=%.3f  jarak ke rute=%.3f m'
                % (self.idx, n - 1, x, y, jarak_min))

    def destroy_node(self):
        try:
            self.kirim(0.0, 0.0)
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = IkutiRute()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
