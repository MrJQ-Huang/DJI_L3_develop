#!/usr/bin/env bash
set -euo pipefail

sensor_ip="${ARS548_SENSOR_IP:-10.13.1.113}"
host_ip="${ARS548_HOST_IP:-}"

if [[ -z "$host_ip" ]]; then
  route_line="$(ip -4 route get "$sensor_ip" 2>/dev/null || true)"
host_ip="$(awk '{
    for (i = 1; i < NF; i++) {
      if ($i == "src") {
        print $(i + 1)
        exit
      }
    }
  }' <<<"$route_line")"
fi

if [[ -z "$host_ip" ]]; then
  echo "Could not determine the host address for ARS548 at $sensor_ip." >&2
  echo "Set ARS548_HOST_IP explicitly or configure a route to the sensor." >&2
  exit 1
fi

address_line="$(ip -4 -o addr show | awk -v wanted="$host_ip" '{
  split($4, address, "/")
  if (address[1] == wanted) {
    print $1 " " $4
    found = 1
  }
} END {
  exit(found ? 0 : 1)
}')" || {
  echo "Host radar address $host_ip is missing." >&2
  echo "Route selection was: $(ip -4 route get "$sensor_ip" 2>/dev/null || true)" >&2
  exit 1
}

echo "ARS548 route: $address_line -> $sensor_ip"
echo "Pinging ARS548 at $sensor_ip (up to 3 attempts)..."
ping_ok=0
for _attempt in 1 2 3; do
  if ping -c 1 -W 1 "$sensor_ip"; then
    ping_ok=1
    break
  fi
done

if (( ping_ok == 0 )); then
  echo "ARS548 did not answer any of the ICMP probes." >&2
  exit 1
fi

echo "ARS548 network check passed."
