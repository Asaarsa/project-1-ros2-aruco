#!/usr/bin/env python3
# misi_photobooth.py
# - LED biru menyala saat robot sampai di kotak biru, LED hijau saat sampai di kotak hijau
# - Kamera robot mengenali objek berdasarkan warna saat robot berjalan dan dicatat di terminal.
# - Photobooth: total 4 foto, masing-masing sekali, disimpan ke hasil_photobooth/<tanggal_jam>/
#     foto1_robot_kotak_biru.png   kamera robot, kotak biru (frame paling jelas selama di zona)
#     foto2_robot_kotak_hijau.png  kamera robot, kotak hijau
#     foto3_atas_led_biru.png      kamera atas, setelah LED biru menyala
#     foto4_atas_led_hijau.png     kamera atas, setelah LED hijau menyala
#   Zona kotak diambil dari kotak_biru / kotak_hijau di rute_lintasan.json,
#   jadi kotak biru dekat finish tidak ikut difoto.
# - LED robot juga dikirim ke RViz lewat topik /led_robot.
#
# Tes LED saja (simulasi harus sedang berjalan):
#   python3 misi_photobooth.py --tes-led
import json
import math
import os
import subprocess
import sys
import threading
import time
from datetime import datetime

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from visualization_msgs.msg import Marker, MarkerArray

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
    np = None

DUNIA = 'arena'
TOPIK_KAMERA_ROBOT = '/camera/image_raw'
TOPIK_KAMERA_ATAS = '/overhead_camera/image_raw'
WARNA_LED = {'biru': (0.0, 0.3, 1.0), 'hijau': (0.0, 1.0, 0.1)}
WARNA_MATI = (0.15, 0.15, 0.15)
DAFTAR_KAMUS = [
    'DICT_4X4_50', 'DICT_5X5_50', 'DICT_6X6_50', 'DICT_ARUCO_ORIGINAL',
    'DICT_4X4_100', 'DICT_4X4_250', 'DICT_4X4_1000', 'DICT_5X5_100',
    'DICT_5X5_250', 'DICT_6X6_100', 'DICT_6X6_250', 'DICT_7X7_50',
]
NAMA_FOTO = {
    ('robot', 'biru'): (0, 'robot_kotak_biru.png'),
    ('robot', 'hijau'): (0, 'robot_kotak_hijau.png'),
    ('atas', 'biru'): (1, 'foto1_atas_led_biru.png'),
    ('atas', 'hijau'): (2, 'foto2_atas_led_hijau.png'),
}
# Rentang warna HSV (OpenCV: H 0-179) untuk objek di lapangan
RENTANG_WARNA = {
    'merah': [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (179, 255, 255))],
    'kuning': [((18, 110, 90), (35, 255, 255))],
    'hijau': [((40, 100, 50), (85, 255, 255))],
    'biru': [((100, 120, 50), (130, 255, 255))],
}
WARNA_GAMBAR = {   # BGR, untuk menggambar kotak label
    'merah': (0, 0, 255), 'kuning': (0, 200, 255),
    'hijau': (0, 200, 0), 'biru': (255, 100, 0),
}
# Rentang warna LED yang menyala (terang dan sangat jenuh)
RENTANG_LED = {
    'biru': ((98, 120, 150), (128, 255, 255)),
    'hijau': ((45, 100, 150), (78, 255, 255)),
}


# ---------------------------------------------------------------- LED (Gazebo)
def jalankan_gz(argumen, batas=8):
    try:
        hasil = subprocess.run(['gz'] + argumen, capture_output=True,
                               text=True, timeout=batas)
        return hasil.returncode, hasil.stdout, hasil.stderr
    except Exception as e:
        return -1, '', str(e)


def cari_id_led():
    """Cari nomor (id) visual LED biru dan hijau di robot lewat info scene Gazebo."""
    kode, teks, galat = jalankan_gz([
        'service', '-s', '/world/%s/scene/info' % DUNIA,
        '--reqtype', 'gz.msgs.Empty', '--reptype', 'gz.msgs.Scene',
        '--timeout', '3000', '--req', ''])
    hasil = {}
    pile, isi = [], []
    for baris in teks.splitlines():
        s = baris.strip()
        if s.endswith('{'):
            pile.append(s[:-1].strip())
            isi.append({})
        elif s == '}':
            if pile:
                jenis, data = pile.pop(), isi.pop()
                if jenis == 'visual' and 'name' in data and 'id' in data:
                    for warna in ('biru', 'hijau'):
                        if 'led_' + warna in data['name']:
                            hasil[warna] = (data['id'], data['name'])
        elif isi:
            if s.startswith('name:'):
                bagian = s.split('"')
                if len(bagian) >= 2:
                    isi[-1]['name'] = bagian[1]
            elif s.startswith('id:'):
                try:
                    isi[-1]['id'] = int(s.split(':')[1])
                except ValueError:
                    pass
    return hasil


def set_led(id_visual, warna, nyala):
    """Ganti warna LED. Mengembalikan (berhasil, pesan)."""
    rgb = WARNA_LED[warna] if nyala else WARNA_MATI
    em = rgb if nyala else (0.0, 0.0, 0.0)
    req = ('id: %d, material { ambient {r:%s g:%s b:%s a:1} '
           'diffuse {r:%s g:%s b:%s a:1} emissive {r:%s g:%s b:%s a:1} }'
           % (id_visual, rgb[0], rgb[1], rgb[2], rgb[0], rgb[1], rgb[2],
              em[0], em[1], em[2]))
    kode, teks, galat = jalankan_gz([
        'service', '-s', '/world/%s/visual_config' % DUNIA,
        '--reqtype', 'gz.msgs.Visual', '--reptype', 'gz.msgs.Boolean',
        '--timeout', '3000', '--req', req])
    return ('true' in teks.lower()), (teks + galat).strip()


def tes_led():
    ids = cari_id_led()
    print('LED ditemukan:', ids)
    if len(ids) < 2:
        print('LED tidak ditemukan. Pastikan simulasi (lomba.launch.py) sedang berjalan.')
        return
    for warna in ('biru', 'hijau'):
        ok, pesan = set_led(ids[warna][0], warna, True)
        print('LED %s NYALA  -> %s %s' % (warna, 'berhasil' if ok else 'GAGAL', pesan))
        time.sleep(2.5)
        ok, pesan = set_led(ids[warna][0], warna, False)
        print('LED %s MATI   -> %s %s' % (warna, 'berhasil' if ok else 'GAGAL', pesan))
    print('Selesai tes LED.')


# ---------------------------------------------------------------- Gambar
def ke_bgr(msg):
    if msg.encoding not in ('rgb8', 'bgr8'):
        raise ValueError('encoding gambar tidak didukung: %s' % msg.encoding)
    arr = np.frombuffer(msg.data, dtype=np.uint8)
    arr = arr.reshape(msg.height, msg.step)[:, :msg.width * 3]
    arr = arr.reshape(msg.height, msg.width, 3)
    if msg.encoding == 'rgb8':
        arr = arr[:, :, ::-1]
    return np.array(arr, dtype=np.uint8, order='C')   # salinan yang bisa digambari


def deteksi_objek(bgr, luas_min=10):
    """Kenali bola dan kotak berdasarkan warna dan bentuk.
    Mengembalikan [(jenis, warna, (x, y, w, h))]."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    hasil = []
    for warna, rentang in RENTANG_WARNA.items():
        mask = None
        for bawah, atas in rentang:
            m = cv2.inRange(hsv, np.array(bawah, dtype=np.uint8),
                            np.array(atas, dtype=np.uint8))
            mask = m if mask is None else cv2.bitwise_or(mask, m)
        kontur = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        for c in kontur:
            luas = cv2.contourArea(c)
            if luas < luas_min:
                continue
            x, y, w, h = cv2.boundingRect(c)
            rasio = w / float(max(h, 1))
            keliling = cv2.arcLength(c, True)
            bulat = 4.0 * math.pi * luas / (keliling * keliling) if keliling > 0 else 1.0
            # kotak = pipih, atau cukup besar tapi tidak bulat (bola selalu bulat)
            pipih = rasio > 2.2 or (luas >= 150 and bulat < 0.78)
            if warna == 'biru' or (warna == 'hijau' and pipih):
                jenis = 'kotak ' + warna
            else:
                jenis = 'bola ' + warna
            hasil.append((jenis, warna, (x, y, w, h)))
    return hasil


def ringkas_objek(objek, kosong='tidak ada objek berwarna'):
    if not objek:
        return kosong
    hitung = {}
    for jenis, _, _ in objek:
        hitung[jenis] = hitung.get(jenis, 0) + 1
    return ', '.join('%s x%d' % (j, n) for j, n in sorted(hitung.items()))


def normalisasi(a):
    return math.atan2(math.sin(a), math.cos(a))


class MisiPhotobooth(Node):
    def __init__(self):
        super().__init__('misi_photobooth')
        self.declare_parameter(
            'file_rute', os.path.expanduser(
                '~/Downloads/ros2_ws/src/my_robot_pkg/config/rute_lintasan.json'))
        self.declare_parameter(
            'folder_hasil', os.path.expanduser('~/Downloads/ros2_ws/hasil_photobooth'))
        self.declare_parameter('topik_kamera_robot', TOPIK_KAMERA_ROBOT)
        self.declare_parameter('topik_kamera_atas', TOPIK_KAMERA_ATAS)
        self.declare_parameter('radius_zona', 0.18)      # m, jarak ke pusat kotak
        self.declare_parameter('selang_foto', 0.7)       # detik, selang cek kamera atas
        self.declare_parameter('luas_kotak_min', 150)    # px^2, kotak lebih kecil = belum jelas
        self.declare_parameter('jeda_led_sim', 0.3)      # detik (waktu simulasi) setelah LED menyala
        self.declare_parameter('kamus_aruco', '')        # kosong = coba otomatis
        self.declare_parameter('id_marker', 0)
        self.declare_parameter('tinggi_marker', 0.044)   # m, tinggi permukaan marker
        self.declare_parameter('ukuran_marker', 0.056)   # m, lebar pelat marker

        with open(self.get_parameter('file_rute').value) as f:
            data = json.load(f)
        self.sx = data['start']['x']
        self.sy = data['start']['y']
        self.syaw = data['start']['yaw']
        self.biru = (data['kotak_biru']['x'], data['kotak_biru']['y'])
        self.hijau = (data['kotak_hijau']['x'], data['kotak_hijau']['y'])
        self.kamera_atas = data.get('kamera_atas')
        if self.kamera_atas is None:
            self.get_logger().warn(
                'Data kamera atas tidak ada di file rute. Jalankan ulang buat_lapangan.py')

        self.radius = self.get_parameter('radius_zona').value
        self.selang = self.get_parameter('selang_foto').value
        self.luas_kotak_min = self.get_parameter('luas_kotak_min').value
        self.jeda_led = self.get_parameter('jeda_led_sim').value
        self.id_marker = self.get_parameter('id_marker').value
        self.tinggi_marker = self.get_parameter('tinggi_marker').value
        self.ukuran_marker = self.get_parameter('ukuran_marker').value
        self.kamus = self.get_parameter('kamus_aruco').value or None
        self.topik_robot = self.get_parameter('topik_kamera_robot').value
        self.topik_atas = self.get_parameter('topik_kamera_atas').value

        base = self.get_parameter('folder_hasil').value
        self.folder = os.path.join(base, datetime.now().strftime('%Y%m%d_%H%M%S'))
        os.makedirs(self.folder, exist_ok=True)

        self.ada_odom = False
        self.ox = self.oy = self.oyaw = 0.0
        self.waktu_sim = None
        self.gambar = {}
        self.jumlah_frame = {'robot': 0, 'atas': 0}
        self.zona = None
        # status 4 foto: masing-masing hanya diambil satu kali
        self.selesai = {'robot': {'biru': True, 'hijau': True},
                        'atas': {'biru': False, 'hijau': False}}
        self.terbaik_robot = None     # frame kamera robot dengan kotak tujuan paling jelas
        self.cadangan_robot = None    # frame robot terakhir (dipakai kalau kotak tak terlihat)
        self.cadangan_atas = None     # frame atas terbaik/terakhir (kalau LED tak terlihat)
        self.terakhir = {'robot': 0.0, 'atas': 0.0}
        self.led_nyala = {'biru': False, 'hijau': False}      # perintah terakhir
        self.led_siap_sim = {'biru': None, 'hijau': None}     # waktu sim LED pasti menyala
        self.id_led = {}
        self.detektor = {}
        self.ringkas_terakhir = None
        self.aruco_siap = cv2 is not None and hasattr(cv2, 'aruco')

        if cv2 is None:
            self.get_logger().error(
                'OpenCV (cv2) tidak ditemukan. Pasang dengan: '
                'sudo apt install python3-opencv python3-numpy')
        elif not self.aruco_siap:
            self.get_logger().warn(
                'cv2.aruco tidak tersedia, foto kamera atas tetap diambil tanpa deteksi ArUco.')

        self.pub_led = self.create_publisher(MarkerArray, '/led_robot', 10)
        self.create_subscription(Odometry, '/odom', self.cb_odom, 10)
        self.create_subscription(
            Image, self.topik_robot,
            lambda msg: self.cb_gambar('robot', msg), qos_profile_sensor_data)
        self.create_subscription(
            Image, self.topik_atas,
            lambda msg: self.cb_gambar('atas', msg), qos_profile_sensor_data)
        self.create_timer(0.1, self.perbarui)
        self.create_timer(0.5, self.deteksi_berjalan)
        self.create_timer(0.5, self.kirim_marker_led)
        self.timer_cek = self.create_timer(10.0, self.cek_kamera_robot)
        threading.Thread(target=self.muat_id_led, daemon=True).start()
        self.get_logger().info('Folder hasil photobooth: %s' % self.folder)
        self.get_logger().info(
            'Kotak biru (%.3f, %.3f)  kotak hijau (%.3f, %.3f)  radius zona %.2f m'
            % (self.biru[0], self.biru[1], self.hijau[0], self.hijau[1], self.radius))
        self.get_logger().info('Kamera robot: %s | kamera atas: %s'
                               % (self.topik_robot, self.topik_atas))
        if self.kamera_atas:
            k = self.kamera_atas
            self.get_logger().info(
                'Kamera atas: tinggi=%.2f m fov=%.2f rad' % (k['z'], k['fov']))

    # ------------------------------------------------------------ callback
    def cb_odom(self, msg):
        self.ox = msg.pose.pose.position.x
        self.oy = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.oyaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                               1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.waktu_sim = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.ada_odom = True

    def cb_gambar(self, nama, msg):
        self.gambar[nama] = msg
        self.jumlah_frame[nama] += 1

    def cek_kamera_robot(self):
        """Beri peringatan (tiap 10 detik) kalau belum ada gambar dari kamera robot."""
        if self.jumlah_frame['robot'] > 0:
            self.timer_cek.cancel()
            return
        topik = sorted(n for n, t in self.get_topic_names_and_types()
                       if 'sensor_msgs/msg/Image' in t)
        self.get_logger().warn(
            'Belum ada gambar dari %s. Topik gambar yang ada: %s. '
            'Kalau kamera robot memakai topik lain, jalankan dengan '
            '--ros-args -p topik_kamera_robot:=<topik>'
            % (self.topik_robot, ', '.join(topik) if topik else '(tidak ada)'))

    def pose_dunia(self):
        c, s = math.cos(self.syaw), math.sin(self.syaw)
        x = self.sx + c * self.ox - s * self.oy
        y = self.sy + s * self.ox + c * self.oy
        return x, y, normalisasi(self.syaw + self.oyaw)

    # ------------------------------------------------------------ LED
    def muat_id_led(self):
        for _ in range(15):
            ids = cari_id_led()
            if 'biru' in ids and 'hijau' in ids:
                self.id_led = ids
                self.get_logger().info(
                    'LED ditemukan: biru id=%d, hijau id=%d'
                    % (ids['biru'][0], ids['hijau'][0]))
                return
            time.sleep(2.0)
        self.get_logger().warn(
            'LED robot tidak ditemukan di Gazebo. Pastikan robot sudah muncul, '
            'lalu jalankan ulang node ini.')

    def atur_led(self, warna, nyala):
        if self.led_nyala[warna] == nyala:
            return
        self.led_nyala[warna] = nyala
        if not nyala:
            self.led_siap_sim[warna] = None
        threading.Thread(target=self._kirim_led, args=(warna, nyala), daemon=True).start()

    def _kirim_led(self, warna, nyala):
        if warna not in self.id_led:
            self.get_logger().warn('LED %s belum ditemukan, perintah dilewati' % warna)
            return
        ok, pesan = set_led(self.id_led[warna][0], warna, nyala)
        if not ok:
            self.get_logger().warn('Gagal mengubah LED %s: %s' % (warna, pesan))
            return
        # LED dianggap pasti menyala setelah jeda singkat (waktu simulasi) dari konfirmasi
        if nyala and self.led_nyala[warna] and self.waktu_sim is not None:
            self.led_siap_sim[warna] = self.waktu_sim + self.jeda_led
            self.get_logger().info('LED %s sudah menyala (terkonfirmasi)' % warna)

    def kirim_marker_led(self):
        """Kirim status LED ke RViz (bola kecil di depan robot)."""
        pesan = MarkerArray()
        for i, (warna, y) in enumerate((('biru', 0.015), ('hijau', -0.015))):
            m = Marker()
            m.header.frame_id = 'base_link'
            m.ns = 'led'
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = 0.037
            m.pose.position.y = y
            m.pose.position.z = 0.032
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.016
            r, g, b = WARNA_LED[warna] if self.led_siap_sim[warna] is not None else WARNA_MATI
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 1.0
            pesan.markers.append(m)
        self.pub_led.publish(pesan)

    # ------------------------------------------------------------ deteksi saat berjalan
    def deteksi_berjalan(self):
        """Catat semua objek yang terlihat kamera robot (bola dan kotak) di terminal."""
        if cv2 is None or 'robot' not in self.gambar:
            return
        try:
            bgr = ke_bgr(self.gambar['robot'])
        except Exception:
            return
        ringkas = ringkas_objek(deteksi_objek(bgr))
        if ringkas != self.ringkas_terakhir:
            self.ringkas_terakhir = ringkas
            self.get_logger().info('Kamera robot melihat: %s' % ringkas)

    # ------------------------------------------------------------ logika zona
    def perbarui(self):
        if not self.ada_odom:
            return
        x, y, yaw = self.pose_dunia()
        db = math.hypot(x - self.biru[0], y - self.biru[1])
        dh = math.hypot(x - self.hijau[0], y - self.hijau[1])
        zona = None
        if db < self.radius and db <= dh:
            zona = 'biru'
        elif dh < self.radius and dh < db:
            zona = 'hijau'

        if zona != self.zona:
            if self.zona:
                self.selesaikan_zona(self.zona)
                self.atur_led(self.zona, False)
                self.get_logger().info(
                    'Robot meninggalkan kotak %s, LED %s mati' % (self.zona, self.zona))
            if zona:
                self.atur_led(zona, True)
                self.get_logger().info('Robot sampai di kotak %s -> LED %s dinyalakan'
                                       % (zona, zona))
                self.terbaik_robot = None
                self.cadangan_robot = None
                self.cadangan_atas = None
            self.zona = zona
            self.terakhir = {'robot': 0.0, 'atas': 0.0}

        if self.zona and cv2 is not None:
            z = self.zona
            sekarang = time.time()
            if not self.selesai['robot'][z] and sekarang - self.terakhir['robot'] >= 0.2:
                self.terakhir['robot'] = sekarang
                self.kandidat_robot(z)
            if not self.selesai['atas'][z] and sekarang - self.terakhir['atas'] >= self.selang:
                self.terakhir['atas'] = sekarang
                self.kandidat_atas(z, x, y, yaw)

    def selesaikan_zona(self, zona):
        """Dipanggil saat robot keluar zona: simpan foto yang masih tertunda."""
        if cv2 is None:
            return
        if not self.selesai['robot'][zona]:
            if self.terbaik_robot is not None:
                self.simpan_foto('robot', zona, self.terbaik_robot)
            elif self.cadangan_robot is not None:
                self.get_logger().warn(
                    'Kotak %s tidak terlihat jelas oleh kamera robot, '
                    'frame terakhir dipakai sebagai foto' % zona)
                self.simpan_foto('robot', zona, self.cadangan_robot,
                                 ' | kotak belum terlihat jelas')
            else:
                self.get_logger().warn(
                    'Tidak ada foto kamera robot untuk kotak %s: tidak ada gambar dari %s'
                    % (zona, self.topik_robot))
        if not self.selesai['atas'][zona]:
            if self.cadangan_atas is not None:
                self.get_logger().warn(
                    'LED %s belum terlihat jelas di foto atas, frame terbaik dipakai' % zona)
                self.simpan_foto('atas', zona, self.cadangan_atas,
                                 self.cadangan_atas['ekstra'])
            else:
                self.get_logger().warn(
                    'Tidak ada foto kamera atas untuk kotak %s: LED belum terkonfirmasi '
                    'menyala (lihat pesan "Gagal mengubah LED")' % zona)

    # ------------------------------------------------------------ geometri kamera atas
    def fokus(self, w):
        return (w / 2.0) / math.tan(self.kamera_atas['fov'] / 2.0)

    def jarak_z(self):
        return self.kamera_atas['z'] - self.tinggi_marker

    def ke_piksel(self, x, y, w, h):
        f, dz = self.fokus(w), self.jarak_z()
        k = self.kamera_atas
        return w / 2.0 + f * (x - k['x']) / dz, h / 2.0 - f * (y - k['y']) / dz

    def ke_dunia_dari_piksel(self, u, v, w, h):
        f, dz = self.fokus(w), self.jarak_z()
        k = self.kamera_atas
        return k['x'] + (u - w / 2.0) * dz / f, k['y'] + (h / 2.0 - v) * dz / f

    def ukuran_marker_px(self, w):
        return self.ukuran_marker * self.fokus(w) / self.jarak_z()

    # ------------------------------------------------------------ ArUco
    def ambil_detektor(self, nama):
        if nama in self.detektor:
            return self.detektor[nama]
        fungsi = None
        kode = getattr(cv2.aruco, nama, None)
        if kode is not None:
            kamus = cv2.aruco.getPredefinedDictionary(kode)
            if hasattr(cv2.aruco, 'ArucoDetector'):
                det = cv2.aruco.ArucoDetector(kamus, cv2.aruco.DetectorParameters())
                fungsi = det.detectMarkers
            else:
                par = cv2.aruco.DetectorParameters_create()
                fungsi = (lambda gambar, kamus=kamus, par=par:
                          cv2.aruco.detectMarkers(gambar, kamus, parameters=par))
        self.detektor[nama] = fungsi
        return fungsi

    def cari_marker(self, bgr, u, v):
        """Cari marker di sekitar posisi perkiraan, lalu di seluruh gambar."""
        h, w = bgr.shape[:2]
        mpx = self.ukuran_marker_px(w)
        skala = 4.0 if mpx < 60 else 1.0       # marker kecil diperbesar dulu
        sisi = int(max(60, 2.2 * mpx))
        x0, x1 = int(max(0, u - sisi)), int(min(w, u + sisi))
        y0, y1 = int(max(0, v - sisi)), int(min(h, v + sisi))
        daerah = [(x0, y0, x1, y1, skala), (0, 0, w, h, 1.0)]
        daftar = [self.kamus] if self.kamus else DAFTAR_KAMUS
        for a, b, c, d, sk in daerah:
            if c - a < 10 or d - b < 10:
                continue
            potong = bgr[b:d, a:c]
            if sk != 1.0:
                potong = cv2.resize(potong, None, fx=sk, fy=sk,
                                    interpolation=cv2.INTER_CUBIC)
            abu = cv2.cvtColor(potong, cv2.COLOR_BGR2GRAY)
            for nama in daftar:
                det = self.ambil_detektor(nama)
                if det is None:
                    continue
                sudut, ids, _ = det(abu)
                if ids is None:
                    continue
                for pts, idm in zip(sudut, ids.flatten()):
                    if int(idm) == self.id_marker:
                        titik = pts.reshape(4, 2) / sk + np.array([a, b])
                        if not self.kamus:
                            self.kamus = nama
                            self.get_logger().info('Kamus ArUco terdeteksi: %s' % nama)
                        return int(idm), titik
        return None

    def cari_led(self, bgr, zona, u, v, yaw, tepat):
        """Cari titik LED menyala di gambar kamera atas di sekitar posisi LED perkiraan.
        (u, v) = pusat marker (piksel). Mengembalikan (cx, cy) atau None."""
        h, w = bgr.shape[:2]
        px_per_m = self.fokus(w) / self.jarak_z()
        dyr = 0.015 if zona == 'biru' else -0.015
        dxr = 0.041       # dari pusat marker ke LED (marker bergeser -0.004, LED di x=0.037)
        lu = u + px_per_m * (math.cos(yaw) * dxr - math.sin(yaw) * dyr)
        lv = v - px_per_m * (math.sin(yaw) * dxr + math.cos(yaw) * dyr)
        rad = 18 if tepat else 120
        x0, x1 = int(max(0, lu - rad)), int(min(w, lu + rad))
        y0, y1 = int(max(0, lv - rad)), int(min(h, lv + rad))
        if x1 - x0 < 4 or y1 - y0 < 4:
            return None
        hsv = cv2.cvtColor(bgr[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
        bawah, atas = RENTANG_LED[zona]
        mask = cv2.inRange(hsv, np.array(bawah, dtype=np.uint8),
                           np.array(atas, dtype=np.uint8))
        kontur = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        terbaik, jarak_terbaik = None, 1e9
        for c in kontur:
            luas = cv2.contourArea(c)
            if luas < 4 or luas > 500:        # LED kecil; kotak berwarna jauh lebih besar
                continue
            mm = cv2.moments(c)
            if mm['m00'] == 0:
                continue
            cx = x0 + mm['m10'] / mm['m00']
            cy = y0 + mm['m01'] / mm['m00']
            d = math.hypot(cx - lu, cy - lv)
            if d < jarak_terbaik:
                terbaik, jarak_terbaik = (cx, cy), d
        return terbaik

    # ------------------------------------------------------------ photobooth
    def ambil_bgr(self, nama):
        msg = self.gambar.get(nama)
        if msg is None:
            return None
        try:
            return ke_bgr(msg)
        except Exception as e:
            self.get_logger().error('Gagal membaca gambar kamera %s: %s' % (nama, e))
            return None

    def tambah_banner(self, bgr, judul, zona, nomor, waktu, info, fs, tebal, ekstra=''):
        tinggi = int(105 * fs)
        gambar = cv2.copyMakeBorder(bgr, tinggi, 0, 0, 0, cv2.BORDER_CONSTANT,
                                    value=(255, 255, 255))
        huruf = cv2.FONT_HERSHEY_SIMPLEX
        cv2.putText(gambar, 'PHOTOBOOTH (%s) - KOTAK %s | LED %s menyala'
                    % (judul, zona.upper(), zona.upper()),
                    (10, int(36 * fs)), huruf, 0.85 * fs, (0, 0, 0), tebal)
        cv2.putText(gambar, 'Waktu: %s | foto %d dari 2%s'
                    % (waktu.strftime('%H:%M:%S'), nomor, ekstra),
                    (10, int(68 * fs)), huruf, 0.7 * fs, (0, 0, 0), tebal)
        cv2.putText(gambar, info, (10, int(96 * fs)), huruf, 0.6 * fs, (0, 0, 0), tebal)
        return gambar

    def simpan_foto(self, seri, zona, kand, ekstra=''):
        """Simpan satu dari 4 foto. Tiap foto hanya disimpan sekali."""
        if self.selesai[seri][zona]:
            return
        nomor, nama = NAMA_FOTO[(seri, zona)]
        bgr = kand['bgr']
        h, w = bgr.shape[:2]
        fs = max(w / 1600.0, 0.55)
        tebal = max(1, int(round(2 * fs)))
        judul = 'kamera robot' if seri == 'robot' else 'kamera atas'
        gambar = self.tambah_banner(bgr, judul, zona, nomor, kand['waktu'],
                                    kand['info'], fs, tebal, ekstra)
        jalur = os.path.join(self.folder, nama)
        cv2.imwrite(jalur, gambar)
        self.selesai[seri][zona] = True
        self.get_logger().info('FOTO %d/2 disimpan: %s | %s%s'
                               % (nomor, jalur, kand['info'], ekstra))
        if all(v for s in self.selesai.values() for v in s.values()):
            self.get_logger().info('Kedua foto sudah tersimpan di %s' % self.folder)

    def kandidat_robot(self, zona):
        """Nilai frame kamera robot; simpan yang kotak tujuannya paling besar/jelas."""
        bgr = self.ambil_bgr('robot')
        if bgr is None:
            return
        huruf = cv2.FONT_HERSHEY_SIMPLEX
        kotak = [o for o in deteksi_objek(bgr) if o[0].startswith('kotak')]
        luas = 0
        for jenis, warna, (bx, by, bw, bh) in kotak:
            cv2.rectangle(bgr, (bx, by), (bx + bw, by + bh), WARNA_GAMBAR[warna], 1)
            cv2.putText(bgr, jenis, (bx, max(10, by - 3)), huruf, 0.4,
                        WARNA_GAMBAR[warna], 1)
            if jenis == 'kotak ' + zona:
                luas = max(luas, bw * bh)
        info = 'Terlihat: ' + ringkas_objek(kotak, 'tidak ada kotak terlihat')
        kand = {'skor': luas, 'bgr': bgr, 'info': info, 'waktu': datetime.now()}
        self.cadangan_robot = kand
        if luas >= self.luas_kotak_min and (
                self.terbaik_robot is None or luas > self.terbaik_robot['skor']):
            self.terbaik_robot = kand

    def led_siap_foto(self, zona):
        """True kalau LED sudah menyala dan ada frame kamera atas yang lebih baru dari itu."""
        batas = self.led_siap_sim.get(zona)
        msg = self.gambar.get('atas')
        if batas is None or not self.led_nyala[zona] or msg is None:
            return False
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        return stamp >= batas

    def kandidat_atas(self, zona, x, y, yaw):
        """Foto kamera atas; hanya setelah LED benar-benar menyala.
        Disimpan begitu LED terlihat di gambar bersama ArUco robot."""
        if self.kamera_atas is None:
            return
        if not self.led_siap_foto(zona):
            return
        bgr = self.ambil_bgr('atas')
        if bgr is None:
            return
        h, w = bgr.shape[:2]
        fs = max(w / 1600.0, 0.55)
        tebal = max(1, int(round(2 * fs)))
        huruf = cv2.FONT_HERSHEY_SIMPLEX

        u, v = self.ke_piksel(x, y, w, h)
        mpx = self.ukuran_marker_px(w)
        temuan = self.cari_marker(bgr, u, v) if self.aruco_siap else None
        # pusat robot di gambar: dari ArUco kalau terbaca, kalau tidak dari odometri
        if temuan is not None:
            pu, pv = temuan[1].mean(axis=0)
        else:
            pu, pv = u, v
        titik_led = self.cari_led(bgr, zona, pu, pv, yaw, temuan is not None)

        # gambar penanda setelah semua deteksi selesai
        cv2.circle(bgr, (int(u), int(v)), max(12, int(0.7 * mpx)), (255, 0, 255), tebal)
        info = 'ArUco: tidak terdeteksi'
        if temuan is not None:
            idm, titik = temuan
            cv2.polylines(bgr, [titik.astype(np.int32)], True, (0, 255, 0), tebal + 1)
            ax, ay = self.ke_dunia_dari_piksel(pu, pv, w, h)
            selisih = math.hypot(ax - x, ay - y) * 100.0
            cv2.putText(bgr, 'ArUco id %d' % idm,
                        (int(pu + 0.6 * mpx) + 5, int(pv - 0.6 * mpx)),
                        huruf, 0.8 * fs, (0, 160, 0), tebal)
            info = ('ArUco id %d: x=%.3f y=%.3f | odom x=%.3f y=%.3f | selisih %.1f cm'
                    % (idm, ax, ay, x, y, selisih))
        if titik_led is not None:
            cv2.circle(bgr, (int(titik_led[0]), int(titik_led[1])), 16, (0, 255, 255), tebal)
            cv2.putText(bgr, 'LED %s' % zona.upper(),
                        (int(titik_led[0]) + 20, int(titik_led[1]) + 25),
                        huruf, 0.8 * fs, (0, 140, 255), tebal)
            ekstra = ' | LED %s terlihat menyala di foto' % zona.upper()
        else:
            ekstra = ' | LED %s belum terlihat di foto' % zona.upper()

        kand = {'bgr': bgr, 'info': info, 'ekstra': ekstra,
                'waktu': datetime.now(), 'led': titik_led is not None}
        if titik_led is not None and temuan is not None:
            self.simpan_foto('atas', zona, kand, ekstra)
        elif (self.cadangan_atas is None or titik_led is not None
              or not self.cadangan_atas['led']):
            self.cadangan_atas = kand      # simpan nanti saat keluar zona kalau perlu

    def destroy_node(self):
        try:
            if self.zona:
                self.selesaikan_zona(self.zona)
        except Exception:
            pass
        for warna in ('biru', 'hijau'):
            if self.led_nyala[warna] and warna in self.id_led:
                set_led(self.id_led[warna][0], warna, False)
        super().destroy_node()


def main():
    if '--tes-led' in sys.argv:
        tes_led()
        return
    rclpy.init()
    node = MisiPhotobooth()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
