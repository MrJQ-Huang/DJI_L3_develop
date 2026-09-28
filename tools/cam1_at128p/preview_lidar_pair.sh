#!/usr/bin/env bash
set -eo pipefail
export PATH="/usr/bin:/bin:$PATH"
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
root="${CAM_LIDAR_DATA_ROOT:-$HOME/cam1_at128p_calibration}"
# Legacy default only: append --serial <device> (and --intrinsics <json>) to
# select another camera. argparse uses the last --serial passed below.
exec /usr/bin/python3 "$(dirname "${BASH_SOURCE[0]}")/live_preview.py" \
  --serial DB2189859 --paired-record --auto-start-lidar \
  --output-dir "$root" \
  --choose-output-dir "$@"
