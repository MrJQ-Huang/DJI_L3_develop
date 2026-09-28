#!/usr/bin/env bash
set -euo pipefail

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source /opt/ros/humble/setup.bash
set -u

if ! command -v rosdep >/dev/null 2>&1; then
  echo "rosdep is required: sudo apt install python3-rosdep" >&2
  exit 1
fi

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
sed -i '/^gbpdistro /d' /etc/ros/rosdep/sources.list.d/20-default.list
rosdep update --rosdistro humble
# The repository contains the upstream aggregate `nebula` manifest but builds
# only the Continental stack and the local BEV tools.  Do not pull unrelated
# LiDAR plugins.  `ament_python` is a colcon build type rather than an apt/rosdep
# package on Humble, so it also needs to be excluded from dependency resolution.
rosdep install --from-paths "$workspace/src" --ignore-src --rosdistro humble -r -y \
  --skip-keys "ament_python nebula_hesai nebula_robosense nebula_velodyne"

echo "ARS548 Nebula dependencies are installed."
