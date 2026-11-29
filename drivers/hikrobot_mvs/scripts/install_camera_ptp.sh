#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "$EUID" != 0 ]]; then
  echo "Run on the THOR host with sudo, not inside the ROS container." >&2
  exit 1
fi
for binary in /usr/sbin/ptp4l /usr/sbin/phc2sys; do
  if [[ ! -x "$binary" ]]; then
    echo "Install linuxptp first: sudo apt-get install linuxptp" >&2
    exit 1
  fi
done
ip link show mgbe3_0 >/dev/null
install -d /etc/linuxptp
install -m 644 "$root/config/camera-ptp4l.conf" /etc/linuxptp/agps-camera.conf
install -m 644 "$root/config/agps-camera-ptp.service" \
  "$root/config/agps-camera-phc.service" /etc/systemd/system/
systemctl daemon-reload
systemctl enable agps-camera-ptp agps-camera-phc
systemctl restart agps-camera-ptp agps-camera-phc
echo "Host camera PTP services started. Enable/check camera PTP with tools/camera_ptp.py."
