#!/usr/bin/env bash
set -euo pipefail

host_ip="${ARS548_HOST_IP:-10.13.1.166}"
sensor_ip="${ARS548_SENSOR_IP:-10.13.1.113}"

echo "Host addresses containing $host_ip:"
ip -brief address | grep -F "$host_ip" || {
  echo "Host radar address $host_ip is missing." >&2
  exit 1
}

echo "Pinging ARS548 at $sensor_ip..."
ping -c 3 -W 1 "$sensor_ip"
echo "ARS548 network check passed."
