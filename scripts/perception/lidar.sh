#!/usr/bin/env bash
# Full PointCloud2 bridge lifecycle. No network changes, builds or ROS installs.
set -euo pipefail
perception_repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$perception_repo"
# ROS lives in the existing container; use a host Python with NumPy for relay.
exec "${PERCEPTION_LIDAR_PYTHON:-/usr/bin/python3}" -m calibration_system.perception.fusion.lifecycle "$@"
