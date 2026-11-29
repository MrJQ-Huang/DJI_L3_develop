#!/usr/bin/env python3
"""Read-only AT128P PTC/gPTP diagnostic sampler (no acquisition handles)."""

import argparse
import json
import math
from pathlib import Path
import socket
import statistics
import struct
import time


def recv_exact(sock, length):
    result = bytearray()
    while len(result) < length:
        chunk = sock.recv(length - len(result))
        if not chunk:
            raise ConnectionError('PTC connection closed before complete response')
        result.extend(chunk)
    return bytes(result)


def query(host, command, payload=b'', *, source_ip=None, interface=None):
    # Read commands only: diagnostics, inventory, configuration and lock threshold.
    if command not in (0x06, 0x07, 0x26, 0x3A):
        raise ValueError('Only read-only PTC commands are permitted')
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.settimeout(3)
        if interface:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, interface.encode() + b'\0')
        if source_ip:
            sock.bind((source_ip, 0))
        sock.connect((host, 9347))
        sock.sendall(struct.pack('!2sBBI', b'Gt', command, 0, len(payload)) + payload)
        magic, echo, code, size = struct.unpack('!2sBBI', recv_exact(sock, 8))
        if magic != b'Gt' or echo != command or code != 0 or size > 4096:
            raise RuntimeError(f'Invalid PTC response: {magic!r}, {echo:#x}, {code}, {size}')
        return recv_exact(sock, size)


def decode_diagnostics(port, timing):
    # Standard PORT_DATA_SET and TIME_STATUS_NP payloads, all fields big endian.
    if len(port) != 26 or len(timing) != 50:
        raise ValueError(f'Unexpected diagnostic lengths: {len(port)}, {len(timing)}')
    return {
        'sensor_clock_identity': port[:8].hex(),
        'port_state': port[10],
        'master_offset_ns': struct.unpack_from('!q', timing, 0)[0],
        'ingress_time_ns': struct.unpack_from('!q', timing, 8)[0],
        'gm_present': struct.unpack_from('!i', timing, 38)[0],
        'gm_identity': timing[42:50].hex(),
    }


def summarize(samples, expected_master):
    offsets = [s['master_offset_ns'] for s in samples]
    fresh = all(b['ingress_time_ns'] > a['ingress_time_ns']
                for a, b in zip(samples, samples[1:]))
    return {
        'samples': len(samples),
        'all_slave': all(s['port_state'] == 9 for s in samples),
        'all_expected_master': all(s['gm_present'] == 1 and
                                   s['gm_identity'] == expected_master for s in samples),
        'fresh_sync_samples': fresh,
        'mean_offset_ns': statistics.mean(offsets),
        'min_offset_ns': min(offsets),
        'max_offset_ns': max(offsets),
        'stddev_offset_ns': statistics.pstdev(offsets),
        'rms_offset_ns': math.sqrt(statistics.mean(x * x for x in offsets)),
        'max_abs_offset_ns': max(abs(x) for x in offsets),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='192.168.1.202')
    parser.add_argument('--duration', type=int, default=60)
    parser.add_argument('--expected-master', required=True,
                        help='16 hexadecimal digits, from master DEFAULT_DATA_SET')
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    if args.duration < 2:
        parser.error('--duration must be at least 2 seconds')
    master = args.expected_master.replace('.', '').replace(':', '').lower()
    if len(master) != 16 or any(c not in '0123456789abcdef' for c in master):
        parser.error('--expected-master must be a 64-bit clock identity')
    config = query(args.host, 0x26)
    threshold = query(args.host, 0x3A)
    if len(config) != 5 or len(threshold) != 2:
        raise RuntimeError('Unrecognized AT128P configuration response')
    samples = []
    for _ in range(args.duration):
        started = time.monotonic()
        sample = decode_diagnostics(query(args.host, 0x06, b'\x02'),
                                    query(args.host, 0x06, b'\x03'))
        sample['host_time_ns'] = time.time_ns()
        samples.append(sample)
        time.sleep(max(0, 1 - (time.monotonic() - started)))
    summary = summarize(samples, master)
    report = {
        'host': args.host, 'expected_master': master,
        'ptp_config_hex': config.hex(),
        'lock_threshold_us': int.from_bytes(threshold, 'big'),
        'note': 'Device-reported servo offsets, not independent ground-truth accuracy '
                'or camera exposure alignment. Shared-switch asymmetry is not measured.',
        'summary': summary, 'samples': samples,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(summary, indent=2), flush=True)
    return 0 if all(summary[k] for k in
                    ('all_slave', 'all_expected_master', 'fresh_sync_samples')) else 1


if __name__ == '__main__':
    raise SystemExit(main())
