#!/usr/bin/env python3
"""Passively verify ARS548 data without raw sockets or device configuration."""
import argparse
import socket
import time


def probe(sensor_ip, host_ip, multicast='224.0.2.2', port=42102, timeout=3.0):
    deadline = time.monotonic() + timeout
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP) as stream:
        stream.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        stream.bind(('', port))
        membership = socket.inet_aton(multicast) + socket.inet_aton(host_ip)
        stream.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, membership)
        while time.monotonic() < deadline:
            stream.settimeout(max(0.001, deadline - time.monotonic()))
            try:
                data, address = stream.recvfrom(65535)
            except socket.timeout:
                break
            if address[0] == sensor_ip and address[1] == 42402 and data:
                return {'sensor_ip': sensor_ip, 'source_port': address[1],
                        'multicast': multicast, 'port': port, 'payload_bytes': len(data)}
    raise TimeoutError(f'未收到 ARS548 {sensor_ip}:42402 → {multicast}:{port} 数据；请检查供电、VLAN 和网线')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sensor-ip', required=True)
    parser.add_argument('--host-ip', required=True)
    parser.add_argument('--timeout', type=float, default=3.0)
    args = parser.parse_args()
    try:
        packet = probe(args.sensor_ip, args.host_ip, timeout=args.timeout)
    except (OSError, ValueError) as exc:
        parser.exit(1, f'ARS548 数据检查失败：{exc}\n')
    print(f"ARS548 数据接入正常：{packet['sensor_ip']}:{packet['source_port']} → "
          f"{packet['multicast']}:{packet['port']}，{packet['payload_bytes']} bytes")


if __name__ == '__main__':
    main()
