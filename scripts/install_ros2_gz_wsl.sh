#!/usr/bin/env bash
set -euo pipefail
export DEBIAN_FRONTEND=noninteractive

echo "=== [1/4] Installing base dependencies and keyrings ==="
apt-get update -y
apt-get install -y curl gnupg lsb-release software-properties-common ca-certificates locales mesa-utils

locale-gen en_US en_US.UTF-8 || true
update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 || true

add-apt-repository -y universe || true

echo "=== [2/4] Adding ROS 2 Humble repository ==="
curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" > /etc/apt/sources.list.d/ros2.list

echo "=== [3/4] Adding OSRF Gazebo Harmonic repository ==="
curl -sSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" > /etc/apt/sources.list.d/gazebo-stable.list

echo "=== [4/4] Installing ros-humble-desktop, Gazebo Harmonic & ros-humble-ros-gzharmonic ==="
apt-get update -y
apt-get install -y \
  ros-humble-desktop \
  ros-humble-xacro \
  ros-humble-joint-state-publisher-gui \
  ros-humble-rqt-plot \
  ros-humble-ros-gzharmonic \
  gz-harmonic \
  python3-colcon-common-extensions \
  python3-rosdep

if ! grep -q "/opt/ros/humble/setup.bash" /root/.bashrc; then
  echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc
fi

source /opt/ros/humble/setup.bash
which ros2 gz rviz2 colcon
ros2 --help | head -n 3
gz sim --versions
echo "=== INSTALL_ROS2_GZ_DONE ==="
