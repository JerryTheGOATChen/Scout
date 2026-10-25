#!/usr/bin/env bash
# One-time setup of a Raspberry Pi 5 running Ubuntu 24.04 Server (arm64) with
# ROS 2 Jazzy already installed (docs/BRINGUP.md, phase 0). Run from the repo root:
#   ./scripts/setup_pi.sh
# Safe to run again: every step checks before it changes anything.
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO"

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "ROS 2 Jazzy is not installed (/opt/ros/jazzy missing): install it first, see docs/BRINGUP.md"
  exit 1
fi
# ROS's setup scripts read unset variables; relax -u while sourcing
set +u; source /opt/ros/jazzy/setup.bash; set -u

echo "== apt packages"
sudo apt update
sudo apt install -y \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
  ros-jazzy-robot-localization ros-jazzy-twist-mux ros-jazzy-foxglove-bridge \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-teleop-twist-keyboard \
  libyaml-cpp-dev zlib1g-dev python3-vcstool python3-colcon-common-extensions \
  python3-rosdep git

echo "== serial port (dialout) and vcgencmd (video) access for $USER"
sudo usermod -aG dialout,video "$USER"

echo "== udev rules (/dev/rplidar, /dev/elegoo)"
sudo cp "$REPO/scripts/99-scout.rules" /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger

echo "== enough USB current for the lidar (Pi 5)"
CFG=/boot/firmware/config.txt
if [ -f "$CFG" ] && ! grep -q '^usb_max_current_enable=1' "$CFG"; then
  echo 'usb_max_current_enable=1' | sudo tee -a "$CFG"
fi

echo "== source dependencies (rplidar_ros with RPLIDAR C1 support; apt's is too old)"
mkdir -p "$REPO/third_party"
if [ ! -d "$REPO/third_party/rplidar_ros" ]; then
  ( cd "$REPO/third_party" && vcs import < "$REPO/scout.repos" )
fi
# Driver bug: it reads each intensity from the reversed index, so intensities
# come out mirrored relative to the ranges (measured on a C1: with the fix,
# zero intensity matches "no return" exactly). Safe to run twice.
sed -i 's/(nodes\[apply_index\]\.quality >> 2)/(nodes[i].quality >> 2)/' \
  "$REPO/third_party/rplidar_ros/src/rplidar_node.cpp"

echo "== anything else the packages need (rosdep)"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update
rosdep install --from-paths "$REPO" --ignore-src -y --rosdistro jazzy

echo "== memory check"
MEM_MB=$(awk '/MemTotal/ {print int($2/1024)}' /proc/meminfo)
SWAP_MB=$(awk '/SwapTotal/ {print int($2/1024)}' /proc/meminfo)
echo "RAM ${MEM_MB} MB, swap ${SWAP_MB} MB"
if [ $((MEM_MB + SWAP_MB)) -lt 6000 ] && [ ! -f /swapfile ]; then
  SWAP_GB=$(( (6000 - MEM_MB - SWAP_MB + 1023) / 1024 ))
  echo "Less than 6 GB of RAM + swap: adding a ${SWAP_GB} GB swap file so the C++ build can't run out."
  sudo fallocate -l "${SWAP_GB}G" /swapfile && sudo chmod 600 /swapfile
  sudo mkswap /swapfile && sudo swapon /swapfile
  echo '/swapfile none swap sw 0 0' | sudo tee -a /etc/fstab
fi
# Each Nav2-heavy compile takes ~1 GB: on a 2 GB Pi build one package at a time
WORKERS=2
[ "$MEM_MB" -lt 3500 ] && WORKERS=1

echo "== build (15-25 min on a Pi 5, longer with 2 GB; tests are skipped on the robot)"
MAKEFLAGS=-j2 colcon build --symlink-install --parallel-workers "$WORKERS" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

if ! grep -q 'elegoo_scout/install/setup.bash' "$HOME/.bashrc"; then
  echo "source /opt/ros/jazzy/setup.bash" >> "$HOME/.bashrc"
  echo "source $REPO/install/setup.bash" >> "$HOME/.bashrc"
fi

echo
echo "Done. Log out and back in (serial port group), reboot once (config.txt), then:"
echo "  ls -l /dev/rplidar /dev/elegoo"
echo "  ros2 run scout_base scout_hw monitor"
