"""P45E transport tests with independent CDR1 fixtures and real subprocess pipes."""

import json
import struct
import subprocess
import sys
import time

import lz4.frame
import numpy as np
import pytest

from calibration_system.air_ground import cdr_light as cdr
from calibration_system.air_ground.recorder import ReplayUavClient, SessionRecorder
from calibration_system.air_ground.uav_client import ClockAlignment, HEADER, PacketReader, SensorFrame, SshOptions, UavSnapshot, UavStreamClient


class Writer:
    def __init__(self, endian='<'):
        self.data = bytearray()
        self.endian = endian

    def put(self, fmt, width, *values):
        self.data.extend(b'\0' * (-len(self.data) % width))
        self.data.extend(struct.pack(self.endian + fmt, *values))

    def blob(self, value):
        self.put('I', 4, len(value))
        self.data.extend(value)

    def string(self, text):
        self.blob(text.encode() + b'\0')

    def header(self):
        self.put('iI', 4, 100, 30)
        self.string('lab')

    def wire(self):
        return (b'\0\1\0\0' if self.endian == '<' else b'\0\0\0\0') + self.data


def cloud_payload(layout=0, endian='<'):
    w = Writer(endian)
    w.header()
    w.put('III', 4, 1, 2, 4)
    for index, field in enumerate(('x', 'y', 'z', 'intensity')):
        w.string(field)
        w.put('I', 4, 4 * index)
        w.put('B', 1, 7)
        w.put('I', 4, 1)
    w.put('B', 1, endian == '>')
    w.put('II', 4, 16, 32)
    xyz = np.arange(8, dtype=endian + 'f4').reshape(2, 4)
    data = xyz.tobytes()
    w.blob(np.frombuffer(data, np.uint8).reshape(2, 16).T.tobytes() if layout else data)
    w.put('B', 1, True)
    return bytes([layout]) + lz4.frame.compress(w.wire()), xyz


def rgb_cdr():
    w = Writer()
    w.header()
    w.string('jpeg')
    w.blob(b'\xff\xd8\xff\xd9')
    return w.wire()


def frame(channel, data):
    return HEADER.pack(b'P45E', channel, len(data)) + data


@pytest.mark.parametrize('layout', [0, 1])
@pytest.mark.parametrize('endian', ['<', '>'])
def test_cloud_raw_transposed_big_little(layout, endian):
    wire, expected = cloud_payload(layout, endian)
    cloud = cdr.decode_cloud(wire)
    assert cloud.data == expected.tobytes()
    assert cloud.header.stamp_ns == 100_000_000_030
    np.testing.assert_array_equal(cloud.xyzi(), expected)
    assert not cloud.xyzi().flags.writeable
    with pytest.raises((ValueError, RuntimeError)):
        cdr.decode_cloud(wire[:-5])


def test_image_and_camera():
    image = cdr.deserialize_compressed_image(rgb_cdr())
    assert image.format == 'jpeg' and image.data == b'\xff\xd8\xff\xd9'
    w = Writer()
    w.header()
    w.put('II', 4, 480, 640)
    w.string('plumb_bob')
    w.put('I', 4, 5)
    w.put('35d', 8, *range(35))
    w.put('6I', 4, *range(6))
    w.put('B', 1, 0)
    camera = cdr.deserialize_camera_info(w.wire())
    assert (camera.width, camera.height, camera.d, camera.k[0], camera.p[-1]) == (640, 480, tuple(range(5)), 5, 34)
    with pytest.raises(ValueError):
        cdr.deserialize_camera_info(w.wire()[:-3])


def test_packet_fragments_and_clock_mapping():
    wire = frame(4, b'{}') + frame(0, b'')
    reader = PacketReader()
    assert list(reader.feed(wire[:7])) == []
    assert list(reader.feed(wire[7:])) == [(4, b'{}'), (0, b'')]
    clock = ClockAlignment()
    a = clock.ping(100)
    clock.pong(dict(token=a['token'], aircraft_ns=150_002_000_000), 100.018)
    b = clock.ping(102)
    clock.pong(dict(token=b['token'], aircraft_ns=152_002_000_000), 102.004)
    assert abs(clock.map(153_000_000_000) - 103) < .005


def test_ssh_config_and_disconnect(tmp_path):
    log = tmp_path / 'control.json'
    fake = """
import json, struct, sys, time
from pathlib import Path
def status(data):
    b=json.dumps(data).encode()
    payload=struct.pack('!4sBI', b'P45E',4,len(b))+b
    sys.stdout.buffer.write(payload[:6]); sys.stdout.buffer.flush()
    sys.stdout.buffer.write(payload[6:]); sys.stdout.buffer.flush()
status({'model':'session','state':'connected','version':2})
with Path(sys.argv[1]).open('w', buffering=1) as output:
    for command in sys.stdin:
        output.write(command)
        if command.strip() == 'disconnect': break
        row=json.loads(command)
        if row.get('cmd') == 'ping':
            status({'model':'clock','state':'pong','token':row['token'],'aircraft_ns':time.time_ns()})
        else:
            status({'model':'config','state':'applied'})
"""
    def process(_args, **kwargs):
        return subprocess.Popen([sys.executable, '-c', fake, str(log)], **kwargs)
    client = UavStreamClient(SshOptions(route_check=False), popen=process)
    client.start()
    client.send({'cmd': 'set_config', 'map_stream': True})
    limit = time.monotonic() + 3
    try:
        while time.monotonic() < limit:
            state = client.latest.read()
            if state.statuses and 'config' in state.statuses and state.rtt_ms:
                assert state.statuses['config']['state'] == 'applied'
                break
            time.sleep(.01)
        else:
            pytest.fail(client.latest.read())
    finally:
        client.close()
    assert client.latest.read().state == 'disconnect'
    assert json.loads(log.read_text().splitlines()[0])['map_stream'] is True
    assert log.read_text().endswith('disconnect\n')


def test_ssh_unexpected_exit():
    client = UavStreamClient(SshOptions(route_check=False),
                             popen=lambda _args, **kw: subprocess.Popen([sys.executable, '-c', 'raise SystemExit(1)'], **kw))
    client.start()
    client._thread.join(3)
    assert client.latest.read().state == 'error'
    assert client._process is None


def test_dual_source_record_replay(tmp_path):
    directory = tmp_path / 'sample'
    recorder = SessionRecorder(directory)
    camera = rgb_cdr()
    stamp = time.monotonic()
    frame = SensorFrame(stamp - .1, stamp, None, {}, 0, True)
    recorder.packet(2, struct.pack('!I', len(camera)) + camera + b'{}', stamp, UavSnapshot(rgb=frame))
    recorder.vehicle({'cloud': np.ones((3, 4))}, {'id': 1})
    recorder.close()
    replay = ReplayUavClient(directory, rate=100, decode_images=False)
    replay.start()
    replay._thread.join(2)
    rgb = replay.latest.read().rgb
    assert rgb.value == b'\xff\xd8\xff\xd9'
    assert rgb.clock_synchronized
    assert abs(rgb.received_monotonic - rgb.capture_monotonic - .001) < .0001
    assert replay.vehicle_latest.read()[1]['cloud'].shape == (3, 4)
    assert replay.latest.read().state == 'disconnect'
