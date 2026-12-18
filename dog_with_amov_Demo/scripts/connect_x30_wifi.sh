#!/usr/bin/env bash
# Switch local Wi-Fi (wlp12s0) to JueYing X30's onboard 5GHz hotspot (X30021369_5G) when unplugging Ethernet.
# Usage:
#   ./scripts/connect_x30_wifi.sh [WIFI_PASSWORD]
set -euo pipefail

SSID="${X30_WIFI_SSID:-X30021369_5G}"
PASS="${1:-}"

echo "[connect_x30_wifi] Disabling wired profile dog-wired-dev (if unplugged) and connecting Wi-Fi to $SSID ..."
nmcli connection down "dog-wired-dev" 2>/dev/null || true
nmcli device wifi rescan 2>/dev/null || true
if [[ -n "$PASS" ]]; then
  nmcli device wifi connect "$SSID" password "$PASS" ifname wlp12s0
else
  nmcli --ask device wifi connect "$SSID" ifname wlp12s0
fi

echo "[connect_x30_wifi] Verifying wireless route and ping to x30-perception (192.168.1.106)..."
ip route get 192.168.1.106
ping -c 2 -W 2 192.168.1.106
echo "[connect_x30_wifi] Wireless link to X30 is READY!"
