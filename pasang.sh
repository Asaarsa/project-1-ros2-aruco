#!/bin/bash
# pasang.sh - memasang simulasi lomba (Gazebo + RViz + photobooth)
# Syarat: Ubuntu 24.04 dengan ROS 2 Jazzy. Folder ini harus berada di ~/Downloads/ros2_ws
set -e
AWAL="$(cd "$(dirname "$0")" && pwd)"
WS="$HOME/Downloads/ros2_ws"

if [ "$AWAL" != "$WS" ]; then
  echo "Folder ros2_ws harus berada di: $WS"
  echo "Sekarang ada di: $AWAL"
  echo "Pindahkan dulu (mv), lalu jalankan skrip ini lagi."
  exit 1
fi

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "ROS 2 Jazzy belum terpasang (butuh Ubuntu 24.04)."
  echo "Panduan: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html"
  exit 1
fi

echo "== 1. Pasang paket yang dibutuhkan =="
sudo apt update
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher ros-jazzy-tf2-ros ros-jazzy-rviz2 \
  python3-colcon-common-extensions python3-opencv python3-numpy

echo "== 2. Sesuaikan jalur ke akun ini =="
# jalur milik pembuat simulasi (/home/zahra) diganti dengan folder home di laptop ini
sed -i "s|/home/zahra|$HOME|g" "$WS"/src/my_robot_pkg/urdf/*.xacro

echo "== 3. Build =="
source /opt/ros/jazzy/setup.bash
cd "$WS"
colcon build --packages-select my_robot_pkg

echo "== 4. Pasang env_lokal.sh =="
cp "$WS/env_lokal.sh" "$HOME/env_lokal.sh"

echo ""
echo "SELESAI. Sekarang buka 4 terminal secara berurutan:"
echo ""
echo "Terminal 1 (Gazebo):"
echo "  cd ~/Downloads/ros2_ws && source ~/env_lokal.sh"
echo "  ros2 launch my_robot_pkg lomba.launch.py"
echo ""
echo "Terminal 2 (RViz), setelah robot muncul di Gazebo:"
echo "  source ~/env_lokal.sh"
echo "  ros2 launch my_robot_pkg rviz.launch.py"
echo ""
echo "Terminal 3 (LED dan photobooth), tunggu tulisan 'LED ditemukan':"
echo "  source ~/env_lokal.sh"
echo "  python3 ~/Downloads/ros2_ws/src/my_robot_pkg/my_robot_pkg/misi_photobooth.py"
echo ""
echo "Terminal 4 (robot berjalan):"
echo "  source ~/env_lokal.sh"
echo "  python3 ~/Downloads/ros2_ws/src/my_robot_pkg/my_robot_pkg/ikuti_rute.py"
echo ""
echo "Hasil foto ada di: ~/Downloads/ros2_ws/hasil_photobooth/"
