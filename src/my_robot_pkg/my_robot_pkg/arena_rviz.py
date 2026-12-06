#!/usr/bin/env python3
# arena_rviz.py
# Menyiapkan isi lapangan untuk RViz:
#   /arena_markers (MarkerArray) : lantai, dinding, bola, kotak, zona, label, panah start/finish
#   /rute          (Path)        : rute rencana robot dari rute_lintasan.json
#   /jejak_robot   (Path)        : jejak robot yang sudah dilewati (dari /odom)
# Semua dalam frame "map" (= koordinat dunia Gazebo).
import json
import math
import os
import xml.etree.ElementTree as ET

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray


def angka(teks, n, bawaan=0.0):
    nilai = [float(v) for v in (teks or '').split()]
    return (nilai + [bawaan] * n)[:n]


def yaw_ke_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class ArenaRviz(Node):
    def __init__(self):
        super().__init__('arena_rviz')
        paket = os.path.expanduser('~/Downloads/ros2_ws/src/my_robot_pkg')
        self.declare_parameter('file_rute', os.path.join(paket, 'config', 'rute_lintasan.json'))
        self.declare_parameter('file_world', os.path.join(paket, 'worlds', 'lapangan.sdf'))
        self.declare_parameter('radius_zona', 0.18)

        with open(self.get_parameter('file_rute').value) as f:
            data = json.load(f)
        self.data = data
        self.sx = data['start']['x']
        self.sy = data['start']['y']
        self.syaw = data['start']['yaw']
        self.titik = data['titik']

        statis = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL,
                            reliability=ReliabilityPolicy.RELIABLE)
        self.pub_marker = self.create_publisher(MarkerArray, '/arena_markers', statis)
        self.pub_rute = self.create_publisher(Path, '/rute', statis)
        self.pub_jejak = self.create_publisher(Path, '/jejak_robot', 10)

        self.marker = self.buat_marker()
        self.rute = self.buat_rute()
        self.jejak = Path()
        self.jejak.header.frame_id = 'map'
        self.terakhir = None

        self.create_subscription(Odometry, '/odom', self.cb_odom, 10)
        self.create_timer(2.0, self.kirim_statis)    # kirim ulang supaya RViz yang telat tetap dapat
        self.create_timer(0.2, self.kirim_jejak)
        self.kirim_statis()
        self.get_logger().info('Penanda lapangan siap: %d marker, rute %d titik'
                               % (len(self.marker.markers), len(self.titik)))

    # ------------------------------------------------------------ penanda lapangan
    def buat_marker(self):
        daftar = MarkerArray()
        nomor = [0]

        def tambah(ns, tipe, x, y, z, yaw, sx, sy, sz, rgba, teks=None):
            m = Marker()
            m.header.frame_id = 'map'
            m.ns = ns
            m.id = nomor[0]
            nomor[0] += 1
            m.type = tipe
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
            (m.pose.orientation.x, m.pose.orientation.y,
             m.pose.orientation.z, m.pose.orientation.w) = yaw_ke_quat(yaw)
            m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            if teks is not None:
                m.text = teks
            daftar.markers.append(m)

        # isi world: lantai, dinding, bola, kotak (dibaca dari lapangan.sdf)
        jalur = self.get_parameter('file_world').value
        try:
            dunia = ET.parse(jalur).getroot().find('world')
            for model in dunia.findall('model'):
                nama = model.get('name')
                if nama in ('tanah_luar', 'overhead_camera', 'lintasan'):
                    continue
                mp = angka(model.findtext('pose'), 6)
                c, s = math.cos(mp[5]), math.sin(mp[5])
                for link in model.findall('link'):
                    for visual in link.findall('visual'):
                        geo = visual.find('geometry')
                        if geo is None:
                            continue
                        box = geo.find('box/size')
                        bola = geo.find('sphere/radius')
                        if box is not None:
                            ukuran, tipe = angka(box.text, 3), Marker.CUBE
                        elif bola is not None:
                            r = float(bola.text)
                            ukuran, tipe = (2 * r, 2 * r, 2 * r), Marker.SPHERE
                        else:
                            continue
                        vp = angka(visual.findtext('pose'), 6)
                        x = mp[0] + c * vp[0] - s * vp[1]
                        y = mp[1] + s * vp[0] + c * vp[1]
                        z = mp[2] + vp[2]
                        rgba = angka(visual.findtext('material/diffuse'), 4, 1.0)
                        tambah(nama.split('_')[0], tipe, x, y, z, mp[5] + vp[5],
                               ukuran[0], ukuran[1], ukuran[2], rgba)
        except Exception as e:
            self.get_logger().warn('Gagal membaca %s: %s' % (jalur, e))

        # zona kotak biru/hijau (lingkaran tipis) dan label
        radius = self.get_parameter('radius_zona').value
        biru = self.data['kotak_biru']
        hijau = self.data['kotak_hijau']
        tambah('zona', Marker.CYLINDER, biru['x'], biru['y'], 0.001, 0.0,
               2 * radius, 2 * radius, 0.002, (0.0, 0.4, 1.0, 0.25))
        tambah('zona', Marker.CYLINDER, hijau['x'], hijau['y'], 0.001, 0.0,
               2 * radius, 2 * radius, 0.002, (0.1, 0.9, 0.1, 0.25))
        putih = (1.0, 1.0, 1.0, 1.0)
        tambah('label', Marker.TEXT_VIEW_FACING, biru['x'], biru['y'], 0.12, 0.0,
               0.0, 0.0, 0.05, putih, 'KOTAK BIRU')
        tambah('label', Marker.TEXT_VIEW_FACING, hijau['x'], hijau['y'], 0.12, 0.0,
               0.0, 0.0, 0.05, putih, 'KOTAK HIJAU')

        # panah dan label start/finish
        mulai = self.data['start']
        akhir = self.data.get('finish')
        oranye = (1.0, 0.45, 0.0, 1.0)
        tambah('arah', Marker.ARROW, mulai['x'], mulai['y'], 0.01, mulai['yaw'],
               0.12, 0.014, 0.014, oranye)
        tambah('label', Marker.TEXT_VIEW_FACING, mulai['x'], mulai['y'], 0.12, 0.0,
               0.0, 0.0, 0.05, putih, 'START')
        if akhir is not None:
            tambah('arah', Marker.ARROW, akhir['x'], akhir['y'], 0.01, akhir['yaw'],
                   0.12, 0.014, 0.014, oranye)
            tambah('label', Marker.TEXT_VIEW_FACING, akhir['x'], akhir['y'], 0.12, 0.0,
                   0.0, 0.0, 0.05, putih, 'FINISH')
        return daftar

    def buat_rute(self):
        rute = Path()
        rute.header.frame_id = 'map'
        for x, y in self.titik:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.position.z = 0.003
            ps.pose.orientation.w = 1.0
            rute.poses.append(ps)
        return rute

    def kirim_statis(self):
        self.pub_marker.publish(self.marker)
        self.pub_rute.publish(self.rute)

    # ------------------------------------------------------------ jejak robot
    def cb_odom(self, msg):
        ox = msg.pose.pose.position.x
        oy = msg.pose.pose.position.y
        c, s = math.cos(self.syaw), math.sin(self.syaw)
        x = self.sx + c * ox - s * oy
        y = self.sy + s * ox + c * oy
        if self.terakhir is not None and math.hypot(x - self.terakhir[0],
                                                    y - self.terakhir[1]) < 0.005:
            return
        self.terakhir = (x, y)
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.pose.position.x = x
        ps.pose.position.y = y
        ps.pose.position.z = 0.005
        ps.pose.orientation.w = 1.0
        self.jejak.poses.append(ps)
        if len(self.jejak.poses) > 5000:
            del self.jejak.poses[:1000]

    def kirim_jejak(self):
        self.pub_jejak.publish(self.jejak)


def main():
    rclpy.init()
    node = ArenaRviz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
