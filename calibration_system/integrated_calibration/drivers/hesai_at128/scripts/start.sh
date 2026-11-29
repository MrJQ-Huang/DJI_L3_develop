#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
bridge="$root/build/at128_bridge"
device_ip="${1:-192.168.1.202}"
host_ip="${2:-192.168.1.88}"
udp_port="${3:-2369}"
correction="${4:-$root/SDK/correction/angle_correction/AT128P_192.168.1.202_Angle_Correction.dat}"
device_udp_src_port="${5:-10000}"
if [[ ! -x "$bridge" ]]; then
  echo "AT128 未编译：请执行 drivers/hesai_at128/scripts/build.sh" >&2
  exit 1
fi
if ! correction="$(realpath -e "$correction")"; then
  echo "角度校正文件不存在：$correction" >&2
  exit 2
fi
set +u
source /opt/ros/humble/setup.bash
set -u
mkdir -p "$root/log"
# Numeric container users have HOME=/ and cannot create /.ros/log. rclcpp
# initializes logging before the SDK, so this must be set for the real GUI
# driver too (not just a root-run CLI probe).
export ROS_LOG_DIR="${ROS_LOG_DIR:-$root/log/ros-${UID}}"
mkdir -p "$ROS_LOG_DIR"
cd "$root/log"
# One reader per user/UDP port, including different GUI instances/checkouts.
lock_root="${XDG_RUNTIME_DIR:-}"
if [[ -z "$lock_root" || ! -d "$lock_root" || ! -w "$lock_root" ]]; then
  lock_root="${TMPDIR:-/tmp}"
fi
if [[ ! -d "$lock_root" || ! -w "$lock_root" ]]; then
  echo "没有可写的运行时目录，无法创建 AT128 独占锁" >&2
  exit 74
fi
lock_file="$lock_root/air-ground-at128-${UID}-${udp_port}.lock"
exec flock -n -E 73 -F "$lock_file" \
  "$bridge" "$device_ip" "$host_ip" "$udp_port" "$correction" "$device_udp_src_port"
