#!/usr/bin/env python3
"""Check Thor sensor routes and the P450 v2.1 forced SSH data entry."""

import argparse
from collections import Counter
import json
from pathlib import Path
import shlex
import subprocess
import sys
import threading
import time

import numpy as np

if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from calibration_system.air_ground.registration import ground_from_odometry
from calibration_system.air_ground.uav_client import CAMERA_INFO, POINTS, RGB, STATUS, SshOptions, UavStreamClient


def wired_route(host):
    output = subprocess.check_output(['ip', 'route', 'get', host], text=True, timeout=2).splitlines()[0]
    args = shlex.split(output)
    if 'dev' not in args or 'via' in args:
        raise ValueError(f'{host} 缺少直连路由')
    device = Path('/sys/class/net') / args[args.index('dev') + 1]
    if (device / 'wireless').exists() or (device / 'phy80211').exists():
        raise ValueError(f'{host} 指向无线接口 {device.name}')
    return output


class Probe:
    def __init__(self):
        self.guard = threading.Lock()
        self.start = None
        self.end = None
        self.channels = Counter()
        self.poses = []
        self.statuses = {}
        self.bytes = 0
        self.capture_mapped = 0

    def receive(self, channel, payload, stamp, snapshot):
        with self.guard:
            if self.start is None or not self.start <= stamp <= self.end:
                return
            self.channels[channel] += 1
            self.bytes += len(payload)
            if channel == STATUS:
                statuses = dict(snapshot.statuses or {})
                for name in ('rgb', 'lidar', 'cloud'):
                    status = statuses.get(name)
                    if status and status is not self.statuses.get(name, (None,))[0]:
                        self.statuses[name] = ((status,) + self.statuses.get(name, ()))[:50]
            if channel == POINTS:
                cloud = snapshot.cloud
                pose = ground_from_odometry(cloud.metadata)
                if pose is not None:
                    self.poses.append((cloud.source_stamp_ns, pose[1], pose[0][:3, 3]))
                self.capture_mapped += cloud.clock_synchronized

    def report(self, snapshot, duration):
        with self.guard:
            poses = tuple(self.poses)
            reset_ids = sorted({pose[1] for pose in poses})
            interval = (poses[-1][0] - poses[0][0]) * 1e-9 if len(poses) > 1 else 0.
            stats = {}
            for name, samples in self.statuses.items():
                values = [s['fps'] for s in samples if s.get('state') == 'running' and 'fps' in s]
                stats[name] = {'state': samples[0]['state'], 'median_fps': float(np.median(values)) if values else None}
            return {
                'protocol': dict((key, value) for key, value in (snapshot.statuses or {}).get('session', {}).items()
                                 if key in ('version', 'protocol_minor', 'capabilities')),
                'window_seconds': duration,
                'source_odometry_seconds': interval,
                'channel_counts': {name: self.channels[number] for name, number in (
                    ('POINTS', POINTS), ('RGB', RGB), ('CAMERA_INFO', CAMERA_INFO), ('STATUS', STATUS))},
                'channel_hz': {name: round(self.channels[number] / duration, 3) for name, number in (
                    ('POINTS', POINTS), ('RGB', RGB), ('CAMERA_INFO', CAMERA_INFO), ('STATUS', STATUS))},
                'valid_odom': len(poses), 'clock_mapped_points': self.capture_mapped,
                'odom_reset_ids': reset_ids, 'odom_strictly_increasing': all(a[0] < b[0] for a, b in zip(poses, poses[1:])),
                'position_range_m': max((float(np.linalg.norm(p[2] - poses[0][2])) for p in poses), default=None),
                'minimum_rtt_ms': snapshot.rtt_ms, 'payload_mbytes_per_sec': self.bytes / duration / 1e6,
                'models': stats, 'ssh_exit_code': snapshot.exit_code, 'clean_disconnect': snapshot.clean_disconnect,
                'message': snapshot.message,
            }


def probe(options, duration, models=False, client=None):
    sampler = Probe()
    client = client or UavStreamClient(options, decode_images=True)
    client._packet_sink = sampler.receive
    client.start()
    sent = False
    try:
        deadline = time.monotonic() + 35.
        while time.monotonic() < deadline:
            snapshot = client.latest.read()
            if snapshot.state == 'error':
                raise RuntimeError(snapshot.message)
            if snapshot.state == 'connected' and not sent:
                hello = (snapshot.statuses or {}).get('session', {})
                if hello.get('version', 0) < 2 or 'registration_cloud' not in hello.get('capabilities', ()):
                    raise RuntimeError('机载软件缺少 v2.1 配准扩展')
                command = {'cmd': 'set_config', 'map_stream': True}
                if models:
                    command['enabled'] = True
                client.send(command)
                sent = True
            statuses = snapshot.statuses or {}
            models_ready = not models or all(statuses.get(model, {}).get('state') == 'running'
                                              for model in ('lidar', 'rgb'))
            if (sent and models_ready and snapshot.rgb is not None and snapshot.camera is not None
                    and snapshot.rtt_ms is not None and snapshot.cloud is not None
                    and ground_from_odometry(snapshot.cloud.metadata) is not None):
                break
            time.sleep(.05)
        else:
            raise RuntimeError('等待 RGB、相机内参、LIO 或双模型就绪超时')
        with sampler.guard:
            sampler.start = time.monotonic()
            sampler.end = sampler.start + duration
        while time.monotonic() < sampler.end:
            if client.latest.read().state != 'connected':
                raise RuntimeError(client.latest.read().message or '机载采集提前退出')
            time.sleep(.05)
    finally:
        client.close()
    final = client.latest.read()
    report = sampler.report(final, duration)
    report['aircraft_clock_to_host_seconds'] = client.clock.map(0)
    # aircraft.sh owns the lock and exits only after its EXIT cleanup. SSH waits for this exit.
    report['locked_session_exited'] = final.clean_disconnect and final.exit_code == 0
    report['passed'] = (all(report['channel_counts'].values()) and report['valid_odom'] >= 2
                        and len(report['odom_reset_ids']) == 1 and report['odom_strictly_increasing']
                        and report['minimum_rtt_ms'] is not None and report['locked_session_exited'])
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--probe-uav', action='store_true')
    parser.add_argument('--key', default=SshOptions.key_path)
    parser.add_argument('--known-hosts', default=SshOptions.known_hosts)
    parser.add_argument('--duration', type=float, default=5.)
    parser.add_argument('--enable-models', action='store_true')
    args = parser.parse_args()
    if not 5. <= args.duration <= 60.:
        parser.error('--duration must be between 5 and 60 seconds')
    options = SshOptions(key_path=args.key, known_hosts=args.known_hosts)
    try:
        measurements = {'routes': {host: wired_route(host) for host in (options.host, '192.168.1.202')}}
        if args.probe_uav:
            measurements['probe'] = probe(options, args.duration, args.enable_models)
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        print(str(error), file=sys.stderr)
        return 1
    print(json.dumps(measurements, ensure_ascii=False, indent=2))
    return int(args.probe_uav and not measurements['probe']['passed'])


if __name__ == '__main__':
    raise SystemExit(main())
