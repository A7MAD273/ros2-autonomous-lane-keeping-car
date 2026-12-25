#!/usr/bin/env bash
# =====================================================================================
#  One-time setup of the Raspberry Pi 5 (Ubuntu 24.04 LTS, 64-bit).
#  Run it from anywhere inside this repository, with internet (Ethernet or Wi-Fi):
#      bash ros2_ws/src/amr_ackermann_hw/scripts/setup_pi.sh
#  It installs ROS 2 Jazzy (if missing), builds the Raspberry Pi libcamera + camera_ros for
#  the Pi Camera v1.3 (OV5647), the simulation package and this package. Takes ~20-30 min
#  (libcamera is compiled). Safe to run again.
# =====================================================================================
set -euo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"     # .../ros2_ws
echo "Workspace: $WS"
. /etc/os-release
[ "$VERSION_ID" = "24.04" ] || { echo "Needs Ubuntu 24.04 (found $VERSION_ID)"; exit 1; }

# ---- 1. ROS 2 Jazzy -------------------------------------------------------------------
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "== Installing ROS 2 Jazzy"
  sudo apt update
  sudo apt install -y software-properties-common curl
  sudo add-apt-repository -y universe
  V=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
      | grep -F tag_name | awk -F\" '{print $4}')
  curl -L -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.${VERSION_CODENAME}_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
  sudo apt update
  sudo apt install -y ros-jazzy-ros-base ros-dev-tools
fi

# ---- 2. Packages ------------------------------------------------------------------------
echo "== Installing packages"
sudo apt update
sudo apt install -y git python3-serial python3-opencv python3-numpy python3-yaml \
  python3-colcon-meson python3-psutil \
  meson ninja-build pkg-config cmake python3-ply python3-jinja2 libyaml-dev \
  libgnutls28-dev openssl libssl-dev libudev-dev libdw-dev libunwind-dev libevent-dev \
  libdrm-dev libjpeg-dev libtiff-dev nlohmann-json3-dev libboost-dev

# ---- 3. Camera: Raspberry Pi libcamera fork + camera_ros, built in the workspace ---------
# (Ubuntu's own libcamera has no Raspberry Pi 5 support: camera_ros README, "Source" option)
cd "$WS/src"
[ -d libcamera ] || git clone --depth 1 https://github.com/raspberrypi/libcamera.git
[ -d camera_ros ] || git clone --depth 1 https://github.com/christianrauch/camera_ros.git
cd "$WS"
set +u; source /opt/ros/jazzy/setup.bash; set -u
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update
rosdep install -y --from-paths src/camera_ros src/amr_ackermann_hw --ignore-src \
  --rosdistro jazzy --skip-keys="libcamera amr_ackermann_sim"

# ---- 4. Permissions: serial port (ESP32), camera, DMA buffers -----------------------------
sudo usermod -aG dialout,video "$USER"
echo 'SUBSYSTEM=="dma_heap", GROUP="video", MODE="0660"' | sudo tee /etc/udev/rules.d/90-dma-heap.rules
sudo udevadm control --reload-rules && sudo udevadm trigger

# ---- 5. Camera detection in /boot/firmware/config.txt -------------------------------------
CFG=/boot/firmware/config.txt
if [ -f "$CFG" ] && ! grep -q '^camera_auto_detect=1' "$CFG"; then
  echo "camera_auto_detect=1" | sudo tee -a "$CFG"
  echo "!! config.txt changed: reboot once after this script"
fi

# ---- 6. Build ----------------------------------------------------------------------------
echo "== Building (libcamera takes a while on the first build)"
colcon build --symlink-install \
  --meson-args -Dpipelines=rpi/vc4,rpi/pisp -Dipas=rpi/vc4,rpi/pisp -Dv4l2=false \
               -Dgstreamer=disabled -Dtest=false -Dlc-compliance=disabled -Dcam=enabled \
               -Dqcam=disabled -Ddocumentation=disabled -Dpycamera=disabled \
  --event-handlers console_cohesion+

grep -q "amr_ackermann_hw" ~/.bashrc || cat >> ~/.bashrc <<RC
# AMR car
source /opt/ros/jazzy/setup.bash
source $WS/install/setup.bash
RC

echo
echo "== Done. Log out and in again (groups), or reboot if config.txt changed."
echo "   Camera check:   cam -l          (should list ov5647)"
echo "   Run the car:    ros2 launch amr_ackermann_hw robot.launch.py"
echo "   Hotspot:        bash $WS/src/amr_ackermann_hw/scripts/setup_hotspot.sh"
echo "   Start at boot:  bash $WS/src/amr_ackermann_hw/scripts/install_autostart.sh"
