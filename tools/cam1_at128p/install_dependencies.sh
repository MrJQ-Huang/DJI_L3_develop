#!/usr/bin/env bash
set -euo pipefail

sudo apt-get update
sudo apt-get install -y \
  build-essential cmake libopencv-dev libpcl-dev \
  python3-opencv python3-numpy python3-scipy python3-matplotlib python3-yaml python3-pyqt5 \
  ros-humble-rclpy ros-humble-sensor-msgs ros-humble-rosbag2 \
  ros-humble-rosbag2-storage-default-plugins

echo "Software dependencies installed. MVS and Hesai vendor SDKs must be installed separately."
