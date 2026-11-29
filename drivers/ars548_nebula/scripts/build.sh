#!/usr/bin/env bash
set -euo pipefail

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source /opt/ros/humble/setup.bash
set -u
# A login shell may put Conda ahead of the ROS-compatible system Python.
# Keep this ROS workspace on the Ubuntu toolchain used by Humble.
export PATH="/opt/ros/humble/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
export PYTHONNOUSERSITE=1
cd "$workspace"

colcon build --symlink-install --packages-up-to nebula_continental nebula_bev_tools \
  --cmake-clean-cache --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=OFF \
  -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DCMAKE_FIND_USE_PACKAGE_REGISTRY=FALSE

echo "Built ARS548 workspace: $workspace/install/setup.bash"
