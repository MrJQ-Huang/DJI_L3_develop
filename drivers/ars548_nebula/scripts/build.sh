#!/usr/bin/env bash
set -euo pipefail

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source /opt/ros/humble/setup.bash
set -u
cd "$workspace"

colcon build --symlink-install --packages-up-to nebula_continental nebula_bev_tools \
  --cmake-clean-cache --cmake-args -DCMAKE_BUILD_TYPE=Release

echo "Built ARS548 workspace: $workspace/install/setup.bash"
