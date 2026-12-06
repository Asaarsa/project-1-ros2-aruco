# Project-1: Simulasi Arsitektur Robot Navigasi Otonom & Docking (ROS 2 Jazzy Jalisco + Gazebo Harmonic)

Dokumentasi resmi **Project-1** untuk mata kuliah **RE502 Arsitektur Sistem Robot Cerdas**, Program Studi **Teknik Robotika**.

- **Penyusun:** Apriyana Putra (`4222411036`)
- **Sistem Operasi:** Ubuntu 24.04
- **Middleware & Simulator:** ROS 2 Jazzy Jalisco & Gazebo Harmonic
- **Video Demo Simulasi:** [Tonton di YouTube](https://youtu.be/n6_4miMmoLY)

---

## Ringkasan Proyek

Proyek ini membangun simulasi robot bergerak otonom di dalam arena lintasan berukuran **60 × 30** (direplikasi pada sisi arena **30 × 30** di Gazebo Harmonic) yang bertugas bernavigasi dari titik **START**, melewati rintangan bola berpasangan berwarna **Hijau** dan **Merah**, menjalankan misi deteksi zona **Kotak Biru** dan **Kotak Hijau** beserta indikator **LED Hijau** (`misi_photobooth.py`), hingga melakukan **docking** ke titik **FINISH**.

Seluruh pergerakan robot, jejak lintasan, umpan kamera atas, dan kamera robot divisualisasikan secara waktu nyata menggunakan **RViz** (`lomba.rviz`) serta dipantau melalui **`rqt_image_view`**. Lokalisasi posisi dan orientasi robot memanfaatkan penanda **ArUco** yang terpasang pada bodi robot.

---

## Arsitektur Sistem & Alur Data

```text
+-----------------------+       +---------------------+       +-------------------------+
|    Gazebo Harmonic    | <---> |   lomba.launch.py   | ----> |   misi_photobooth.py    |
|  worlds/lapangan.sdf  |       |   (ros_gz_bridge)   |       | Deteksi Kotak & LED     |
| - Arena & Obstacle    |       | - Twist <-> gz.Twist|       +-------------------------+
| - Robot + ArUco Tag   |       | - TF & Odometry     | ----> |      ikuti_rute.py      |
| - Kamera Atas & Robot |       | - ArUco & Fusion    |       | Navigasi 276 Titik Rute |
+-----------------------+       +---------------------+       +-------------------------+
                                           |                               |
                                           v                               v
                                +---------------------+       +-------------------------+
                                |   rqt_image_view    |       |          RViz           |
                                | Debug ArUco & Warna |       |       lomba.rviz        |
                                +---------------------+       | (39 Marker, Jejak, Cam) |
                                                              +-------------------------+
```

---

## Struktur Workspace & Paket (`my_robot_pkg`)

```text
ros2_ws/
├── hasil_photobooth/
│   └── 20261206_211012/          # Hasil tangkapan foto misi & status LED
└── src/
    └── my_robot_pkg/
        ├── launch/
        │   ├── lomba.launch.py   # Peluncur Gazebo Harmonic, spawn robot & bridge
        │   └── rviz.launch.py    # Peluncur RViz, static_transform_publisher & arena_rviz
        ├── my_robot_pkg/
        │   ├── misi_photobooth.py # Skrip deteksi kotak biru/hijau & kontrol LED hijau
        │   └── ikuti_rute.py      # Skrip kontrol navigasi mengikuti 276 titik rute
        ├── rviz/
        │   └── lomba.rviz        # Konfigurasi tampilan RViz (TopDownOrtho, Kamera Atas & Robot)
        └── worlds/
            └── lapangan.sdf      # Dunia simulasi Gazebo (bola_hijau, bola_merah, zona & dock)
```

---

## Prasyarat

- **Ubuntu 24.04**
- **ROS 2 Jazzy Jalisco**
- **Gazebo Harmonic** (`ros_gz_sim`, `ros_gz_bridge`)
- **RViz2** dan **`rqt_image_view`**
- **OpenCV / ArUco** (untuk deteksi penanda ArUco)

---

## Cara Menjalankan Simulasi

Buka empat panel terminal (misalnya menggunakan **Tilix**), lalu pastikan lingkungan workspace sudah di-*source* pada setiap terminal (`source ~/env_lokal.sh`).

### 1. Jalankan Simulasi Gazebo Harmonic
```bash
cd ~/Downloads/ros2_ws && source ~/env_lokal.sh
ros2 launch my_robot_pkg lomba.launch.py
```

### 2. Jalankan Visualisasi RViz
```bash
source ~/env_lokal.sh
ros2 launch my_robot_pkg rviz.launch.py
```

### 3. Jalankan Misi Photobooth
```bash
source ~/env_lokal.sh
python3 ~/Downloads/ros2_ws/src/my_robot_pkg/my_robot_pkg/misi_photobooth.py
```

### 4. Jalankan Navigasi Rute & Docking
```bash
source ~/env_lokal.sh
python3 ~/Downloads/ros2_ws/src/my_robot_pkg/my_robot_pkg/ikuti_rute.py
```

### 5. (Opsional) Pantau Aliran Kamera dengan RQT
```bash
ros2 run rqt_image_view rqt_image_view
```
Topik kamera yang tersedia:
- `/overhead_camera/image_raw`
- `/robot_camera/image_raw`
- `/aruco/debug_image`
- `/color/debug_image`

---

## Hasil Pengujian & Verifikasi

| Komponen / Node | Hasil Pengujian Aktual |
| :--- | :--- |
| **Gazebo Harmonic (`lomba.launch.py`)** | `Entity creation successful` (`create-3` selesai bersih); `ros_gz_bridge` aktif meneruskan `geometry_msgs/msg/Twist` ke `gz.msgs.Twist`. |
| **RViz (`arena_rviz` & `lomba.rviz`)** | `Penanda lapangan siap: 39 marker, rute 276 titik`; menampilkan `Kamera Atas`, `Kamera Robot`, `Lapangan`, `Jejak robot`, zona `KOTAK BIRU`/`HIJAU`, dan penanda `START`/`FINISH`. |
| **Misi Photobooth (`misi_photobooth.py`)** | Mendeteksi koordinat `Kotak biru (-0.482, -0.348)` dan `kotak hijau (-0.349, -0.497)`, menyimpan dua foto termasuk `foto2_atas_led_hijau.png` dengan LED hijau menyala, lalu mematikan LED saat robot meninggalkan kotak hijau. |
| **Navigasi Rute (`ikuti_rute.py`)** | Robot mengikuti 276 titik rute dengan galat posisi `0.001 m – 0.009 m` (`titik 258/275` dan `273/275`) dan berakhir pada status `Selesai: robot sampai di ujung rute.` |

---

## Dokumentasi Visual & Demo

Tambahkan tangkapan layar berikut ke folder `docs/` pada repositori GitHub Anda agar tampilan `README.md` makin lengkap:
- `docs/gazebo_lapangan.png` — Tampilan arena `lapangan.sdf` di Gazebo Harmonic.
- `docs/rviz_lomba.png` — Visualisasi RViz (`lomba.rviz`).
- `docs/terminal_selesai.png` — Log terminal Tilix setelah seluruh misi selesai.

**Video Demo Simulasi:** [https://youtu.be/n6_4miMmoLY](https://youtu.be/n6_4miMmoLY)
