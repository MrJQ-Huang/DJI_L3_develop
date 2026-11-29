#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "$EUID" != 0 ]]; then
  echo "Run on the THOR host with sudo." >&2
  exit 1
fi
test -x "$root/build/ptp-master/agps-ptp4l-at128"
test -x /usr/sbin/phc2sys
systemctl is-active --quiet agps-camera-phc.service
ip link show mgbe2_0 >/dev/null
install -d /usr/local/libexec /etc/linuxptp
install -m 755 "$root/build/ptp-master/agps-ptp4l-at128" /usr/local/libexec/
install -m 644 "$root/config/at128-ptp4l.conf" /etc/linuxptp/agps-at128.conf
install -m 644 "$root/config/agps-at128-ptp.service" \
  "$root/config/agps-at128-phc.service" /etc/systemd/system/
systemctl daemon-reload
systemctl enable agps-at128-phc agps-at128-ptp
systemctl restart agps-at128-phc agps-at128-ptp
echo "AT128 timing started. Validate sensor diagnostics before recording data."
