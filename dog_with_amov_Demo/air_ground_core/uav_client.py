"""Background P45E SSH session with a monotonic host timeline."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, replace
import json
import os
from pathlib import Path
import queue
import re
import selectors
import struct
import subprocess
import threading
import time
from types import MappingProxyType

import numpy as np

from .latest_slot import LatestSlot
from .cdr_light import decode_cloud, deserialize_camera_info, deserialize_compressed_image


HEADER = struct.Struct('!4sBI')
LENGTH = struct.Struct('!I')
MAX_PACKET = 16 * 1024 * 1024
HEARTBEAT, POINTS, RGB, CAMERA_INFO, STATUS = range(5)
SENSOR_CHANNELS = {POINTS: 'cloud', RGB: 'rgb', CAMERA_INFO: 'camera'}


def freeze(value):
    if isinstance(value, dict):
        return MappingProxyType({k: freeze(v) for k, v in value.items()})
    if isinstance(value, (list, tuple)):
        return tuple(freeze(item) for item in value)
    return value


class PacketReader:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        cursor = 0
        while len(self.buffer) - cursor >= HEADER.size:
            magic, channel, size = HEADER.unpack_from(self.buffer, cursor)
            if magic != b'P45E' or size > MAX_PACKET:
                raise ValueError('机载 P45E 帧头无效')
            start = cursor + HEADER.size
            end = start + size
            if len(self.buffer) < end:
                break
            yield channel, bytes(self.buffer[start:end])
            cursor = end
        if cursor:
            del self.buffer[:cursor]


def split_payload(payload):
    if len(payload) <= 4:
        raise ValueError('Truncated P45E payload')
    (size,) = LENGTH.unpack_from(payload)
    if not 0 < size < len(payload) - 4:
        raise ValueError('Invalid P45E body length')
    return payload[4:4 + size], json.loads(payload[4 + size:])


class ClockAlignment:
    def __init__(self):
        self.samples = deque(maxlen=12)
        self.outstanding = {}
        self.sequence = 0

    def ping(self, now):
        self.sequence += 1
        self.outstanding = {key: value for key, value in self.outstanding.items() if now - value < 15.}
        self.outstanding[self.sequence] = now
        return {'cmd': 'ping', 'token': self.sequence}

    def pong(self, message, now):
        start = self.outstanding.pop(message.get('token'), None)
        ns = message.get('aircraft_ns')
        if start is None or not isinstance(ns, int) or not 0 <= now - start < 2:
            return
        mapped = self.map(ns)
        if mapped is not None and abs(mapped - (start + now) / 2) > .6:
            self.samples.clear()
        self.samples.append((now - start, ns, (start + now) / 2))

    def map(self, ns):
        if not self.samples:
            return None
        _, source, host = min(self.samples, key=lambda sample: sample[0])
        return host + (ns - source) * 1e-9

    @property
    def rtt_ms(self):
        return min(entry[0] for entry in self.samples) * 1000. if self.samples else None


@dataclass(frozen=True)
class SensorFrame:
    capture_monotonic: float
    received_monotonic: float
    value: object
    metadata: object
    source_stamp_ns: int
    clock_synchronized: bool


@dataclass(frozen=True)
class UavSnapshot:
    state: str = 'disconnect'
    message: str = ''
    cloud: SensorFrame | None = None
    rgb: SensorFrame | None = None
    camera: SensorFrame | None = None
    statuses: object = None
    rtt_ms: float | None = None
    exit_code: int | None = None
    clean_disconnect: bool = False


@dataclass(frozen=True)
class SshOptions:
    host: str = '192.168.1.50'
    port: int = 22
    user: str = 'amov'
    key_path: str = '~/.ssh/p450_x30_perception_ed25519'
    known_hosts: str = '~/.ssh/known_hosts'
    route_check: bool = True

    def command(self):
        if (not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9_.:-]*', self.host)
                or not re.fullmatch(r'[a-zA-Z0-9_][a-zA-Z0-9_.-]*', self.user)
                or not 1 <= self.port <= 65535):
            raise ValueError('SSH 主机、账号或端口无效')
        path = str(Path(self.key_path).expanduser())
        known = str(Path(self.known_hosts).expanduser())
        return ['ssh', '-F', '/dev/null', '-T', '-p', str(self.port), '-o', 'BatchMode=yes',
                '-o', 'IdentitiesOnly=yes', '-o', 'StrictHostKeyChecking=yes', '-o', 'HostKeyAlgorithms=ssh-ed25519',
                '-o', 'UserKnownHostsFile=' + known, '-o', 'GlobalKnownHostsFile=/dev/null',
                '-o', 'ConnectTimeout=5',
                '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2',
                '-i', path, '--', self.user + '@' + self.host]


class UavStreamClient:
    def __init__(self, options=None, popen=None, packet_sink=None, decode_images=True):
        self.options = options or SshOptions()
        self._popen = popen or subprocess.Popen
        self._packet_sink = packet_sink
        self.decode_images = decode_images
        self.latest = LatestSlot()
        self.latest.put(UavSnapshot())
        self._commands = queue.Queue(maxsize=32)
        self._stop = threading.Event()
        self._thread = None
        self._process = None
        self._pending_ack_seq = None
        self.clock = ClockAlignment()

    def start(self):
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self.clock = ClockAlignment()
        self._commands = queue.Queue(maxsize=32)
        self.latest.put(UavSnapshot('connecting'))
        self._thread = threading.Thread(target=self._run, name='P450 SSH', daemon=True)
        self._thread.start()

    def send(self, command):
        if command == 'disconnect' or isinstance(command, dict) and command.get('cmd') == 'disconnect':
            self.request_stop()
            return
        wire = command if isinstance(command, str) else json.dumps(command, allow_nan=False)
        if len(wire.encode()) > 4096 or '\n' in wire or '\r' in wire:
            raise ValueError('无效的 P45E 控制行')
        self._commands.put_nowait(wire)

    def request_stop(self):
        self._stop.set()

    def close(self, timeout=7.0):
        self.request_stop()
        if self._thread:
            self._thread.join(timeout)

    def _frame(self, value, meta, stamp, now):
        mapped = self.clock.map(stamp)
        received = meta.get('aircraft_received_ns')
        if isinstance(received, int) and abs(stamp - received) > 2_000_000_000:
            mapped = None
        valid = mapped is not None and now - 3 < mapped <= now + .05
        return SensorFrame(mapped if valid else now, now, value, freeze(meta), stamp, valid)

    def _receive(self, channel, payload, when, replay_capture=None):
        snapshot = self.latest.read()
        if channel == POINTS:
            body, meta = split_payload(payload)
            pseq = meta.get('points_seq')
            if isinstance(pseq, int):
                self._pending_ack_seq = pseq
            cloud = decode_cloud(body)
            snapshot = replace(snapshot, cloud=self._frame(cloud.xyzi(), meta, cloud.header.stamp_ns, when))
        elif channel == RGB:
            if payload[:4] in (b'\x00\x01\x00\x00', b'\x00\x00\x00\x00'):
                try:
                    body, meta = split_payload(payload)
                except (ValueError, UnicodeDecodeError):
                    body, meta = payload, {}
            else:
                body, meta = split_payload(payload)
            image = deserialize_compressed_image(body)
            value = image.data
            if self.decode_images:
                import cv2

                value = cv2.imdecode(np.frombuffer(value, np.uint8), cv2.IMREAD_COLOR)
                if value is None:
                    raise ValueError('D435i 图像 JPEG 无效')
                value.setflags(write=False)
            snapshot = replace(snapshot, rgb=self._frame(value, meta, image.header.stamp_ns, when))
        elif channel == CAMERA_INFO:
            value = deserialize_camera_info(payload)
            snapshot = replace(snapshot, camera=self._frame(value, {}, value.header.stamp_ns, when))
        elif channel == STATUS:
            data = json.loads(payload)
            model, state = data.get('model'), data.get('state')
            if model == 'clock' and state == 'pong':
                self.clock.pong(data, when)
                snapshot = replace(snapshot, rtt_ms=self.clock.rtt_ms)
            else:
                statuses = dict(snapshot.statuses or {})
                statuses[model] = freeze(data)
                state = 'connected' if model == 'session' and state == 'connected' else snapshot.state
                snapshot = replace(snapshot, state=state, statuses=MappingProxyType(statuses))
        if replay_capture is not None and channel in SENSOR_CHANNELS:
            name = SENSOR_CHANNELS[channel]
            frame = replace(getattr(snapshot, name), capture_monotonic=replay_capture, clock_synchronized=True)
            snapshot = replace(snapshot, **{name: frame})
        self.latest.put(snapshot)
        if self._packet_sink is not None:
            self._packet_sink(channel, payload, when, snapshot)

    def _run(self):
        process = None
        stderr = bytearray()
        error = ''
        clean = False
        try:
            args = self.options.command()
            if self.options.route_check:
                result = subprocess.run(['ip', 'route', 'get', self.options.host],
                                        capture_output=True, text=True, timeout=2)
                if result.returncode:
                    raise RuntimeError('到飞机的路由不可达')
            if self._stop.is_set():
                return
            process = self._process = self._popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                                  stderr=subprocess.PIPE, bufsize=0)
            self._exchange(process, stderr)
        except (OSError, ValueError, TypeError, RuntimeError, subprocess.TimeoutExpired) as problem:
            error = str(problem)
        finally:
            if process is not None:
                clean = self._terminate(process)
            self._process = None
            last = self.latest.read()
            detail = stderr.decode(errors='replace').strip().splitlines()
            if error and detail:
                error += ' · ' + detail[-1][:240]
            self.latest.put(replace(last, state='error' if error else 'disconnect', message=error,
                                    exit_code=process.returncode if process is not None else None,
                                    clean_disconnect=self._stop.is_set() and clean and not error))

    def _exchange(self, process, stderr):
        reader = PacketReader()
        last = timestamp = time.monotonic()
        next_ping = timestamp
        with selectors.DefaultSelector() as selector:
            selector.register(process.stdout, selectors.EVENT_READ, 'stream')
            selector.register(process.stderr, selectors.EVENT_READ, 'stderr')
            while not self._stop.is_set():
                for desc, _ in selector.select(.12):
                    data = os.read(desc.fd, 65536)
                    if desc.data == 'stderr':
                        if not data:
                            selector.unregister(desc.fd)
                        stderr.extend(data)
                        if len(stderr) > 8192:
                            del stderr[:-8192]
                        continue
                    if not data:
                        if not self._stop.is_set():
                            raise RuntimeError('机载 SSH 数据流已结束')
                        return
                    last = time.monotonic()
                    for channel, payload in reader.feed(data):
                        if channel != HEARTBEAT:
                            self._receive(channel, payload, last)
                timestamp = time.monotonic()
                if timestamp - last > 10:
                    raise RuntimeError('机载数据流超时')
                if self.latest.read().state != 'connected':
                    continue
                wrote = False
                if self._pending_ack_seq is not None:
                    ack_seq, self._pending_ack_seq = self._pending_ack_seq, None
                    process.stdin.write((json.dumps({'cmd': 'ack', 'seq': ack_seq}) + '\n').encode())
                    wrote = True
                while not self._commands.empty():
                    process.stdin.write((self._commands.get_nowait() + '\n').encode())
                    wrote = True
                if timestamp >= next_ping:
                    process.stdin.write((json.dumps(self.clock.ping(timestamp)) + '\n').encode())
                    next_ping = timestamp + 2
                    wrote = True
                if wrote:
                    process.stdin.flush()

    @staticmethod
    def _terminate(process):
        sent = False
        if process.poll() is None:
            try:
                process.stdin.write(b'disconnect\n')
                process.stdin.close()
                sent = True
            except OSError:
                pass
            process.stdin = None
            try:
                process.communicate(timeout=4.5)
            except subprocess.TimeoutExpired:
                process.terminate()
                try:
                    process.wait(timeout=1.)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=.5)
        for stream in (process.stdin, process.stdout, process.stderr):
            if stream is not None:
                stream.close()
        return sent and process.returncode == 0
