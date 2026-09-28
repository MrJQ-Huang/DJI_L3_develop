#!/usr/bin/env bash
set -euo pipefail

if [[ "${1:-at128p}" != at128p ]]; then
  echo "Usage: $0 [at128p]" >&2
  exit 2
fi

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
export AT128_POINTCLOUD_TOPIC=/at128p/lidar_points
exec bash "$root/drivers/hesai_at128/scripts/start.sh" \
  "${AT128P_DEVICE_IP:-192.168.1.202}" \
  "${AT128P_HOST_IP:-192.168.1.88}" \
  "${AT128P_UDP_PORT:-2369}" \
  "${AT128P_CORRECTION_FILE:-$root/drivers/hesai_at128/SDK/correction/angle_correction/AT128P_192.168.1.202_Angle_Correction.dat}" \
  "${AT128P_SOURCE_PORT:-10000}"
