"""Run inside the existing ROS container; emit complete original cloud bytes.

Wire format: little-endian uint64 metadata size + uint64 payload size, UTF-8
JSON metadata, then the original PointCloud2.data bytes. stderr is diagnostics.
Only a driver started here is stopped here. Closing stdin stops this process.
"""
import json
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import tempfile
from threading import Event, Thread
import time


def probe_return_mode(interface):
    """Read-only 4.3 packet layout from the bundled Hesai SDK definitions."""
    sock = None
    try:
        sock = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(3))
        sock.bind((interface, 0))
        sock.settimeout(.3)
        begin = time.monotonic()
        while time.monotonic()-begin < 3:
            try:
                packet, _ = sock.recvfrom(65535)
            except socket.timeout:
                continue
            if len(packet) < 42 or packet[12:14] != b'\x08\x00':
                continue
            ip = packet[14:]
            if ip[9] != 17 or socket.inet_ntoa(ip[12:16]) != '192.168.1.202':
                continue
            udp = ip[(ip[0] & 15)*4:]
            if int.from_bytes(udp[2:4], 'big') != 2369:
                continue
            data = udp[8:]
            if len(data) < 1100 or data[:4] != bytes.fromhex('eeff0403'):
                continue
            lasers, blocks, _, _, echoes, _ = data[6:12]
            tail = 12+blocks*(3+lasers*4)+4
            if tail+24 >= len(data):
                continue
            mode = data[tail+24]
            return dict(mode={0x37:'strongest',0x38:'last',0x39:'dual'}.get(mode,'unknown'),
                        mode_hex=hex(mode), echo_number=echoes, source='live UDP 4.3 header/tail')
        return dict(mode='unknown', reason='no matching packet observed')
    except OSError as exc:
        return dict(mode='unknown', reason=str(exc))
    finally:
        if sock is not None:
            sock.close()


def main():
    import numpy as np
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from calibration_system.integrated_calibration.lidar.devices import device_defaults, read_identity, DRIVER_ROOT
    start_driver = '--start-driver' in sys.argv
    profile = device_defaults('AT128')
    identity = read_identity('AT128', profile)
    identity.pop('inventory_hex', None)
    return_mode = probe_return_mode(identity['interface'])
    stop = Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())

    def controls():
        for line in sys.stdin:
            if line.strip() == 'stop':
                break
        stop.set()

    Thread(target=controls, daemon=True).start()
    driver = None
    with tempfile.TemporaryDirectory(prefix='xsim-ros-source-') as temp:
        os.environ['ROS_LOG_DIR'] = temp + '/ros-log'
        os.environ['RCUTILS_LOGGING_USE_STDOUT'] = '0'
        rclpy.init()
        node = rclpy.create_node('xsim_pointpillars_cloud_source')
        messages_seen = 0

        def callback(msg):
            nonlocal messages_seen
            if stop.is_set():
                return
            messages_seen += 1
            if start_driver and messages_seen == 1:
                print('Discard first SDK startup message: it may start mid-scan', file=sys.stderr, flush=True)
                return
            sensor_time = None
            ts = next((f for f in msg.fields if f.name == 'timestamp'), None)
            if ts is not None and ts.datatype == 8 and msg.width and msg.height:
                values = np.ndarray((msg.height, msg.width), dtype='>f8' if msg.is_bigendian else '<f8',
                    buffer=msg.data, offset=ts.offset, strides=(msg.row_step, msg.point_step))
                low, high = float(values.min()), float(values.max())
                sensor_time = dict(min_s=low, max_s=high, span_ms=(high-low)*1000,
                    agrees_with_host_publish_within_5s=abs(msg.header.stamp.sec + msg.header.stamp.nanosec/1e9-high)<5,
                    semantics='SDK packet sensor time; not per-laser firing time correction')
            meta = dict(identity=identity, frame_id=msg.header.frame_id, return_mode_probe=return_mode,
                sensor_time=sensor_time, startup_messages_discarded=1 if start_driver else 0,
                stamp_sec=msg.header.stamp.sec, stamp_nanosec=msg.header.stamp.nanosec,
                header_timestamp_semantics='host_publish_time_not_hardware_scan_time',
                received_unix_ns=time.time_ns(), received_monotonic=time.monotonic(),
                width=msg.width, height=msg.height, point_step=msg.point_step,
                row_step=msg.row_step, is_bigendian=msg.is_bigendian,
                fields=[dict(name=f.name, offset=f.offset, datatype=f.datatype, count=f.count)
                        for f in msg.fields])
            header = json.dumps(meta).encode()
            try:
                sys.stdout.buffer.write(struct.pack('<QQ', len(header), len(msg.data)))
                sys.stdout.buffer.write(header)
                sys.stdout.buffer.write(bytes(msg.data))
                sys.stdout.buffer.flush()
            except BrokenPipeError:
                stop.set()

        node.create_subscription(PointCloud2, '/calibration/at128/points', callback,
                                 qos_profile_sensor_data)
        log = open(temp + '/driver.log', 'w+')
        try:
            if start_driver:
                env = os.environ.copy()
                env.update(HESAI_MODEL='AT128', HESAI_FRAME_ID='at128_lidar',
                           HESAI_NODE_NAME='xsim_owned_at128',
                           AT128_POINTCLOUD_TOPIC='/calibration/at128/points',
                           HESAI_PREVIEW_SOCKET=temp + '/unused.sock')
                driver = subprocess.Popen([str(DRIVER_ROOT / 'build/at128_bridge'),
                    profile['device_ip'], profile['host_ip'], str(profile['port']),
                    profile['correction'], str(profile['source_port'])],
                    cwd=temp, env=env, stdout=log, stderr=subprocess.STDOUT)
            while not stop.is_set():
                if driver is not None and driver.poll() is not None:
                    raise RuntimeError('Owned AT128 driver exited')
                rclpy.spin_once(node, timeout_sec=.1)
        finally:
            if driver is not None and driver.poll() is None:
                driver.send_signal(signal.SIGINT)
                try:
                    driver.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    driver.kill()
                    driver.wait(timeout=3)
            node.destroy_node()
            rclpy.shutdown()
            log.flush()
            log.seek(0)
            print(log.read(), file=sys.stderr)
            log.close()


if __name__ == '__main__':
    main()
