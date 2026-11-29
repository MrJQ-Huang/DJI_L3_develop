"""Bounded asynchronous recording and replay on the vehicle monotonic timeline."""

import io
import json
from pathlib import Path
import queue
import struct
import threading
import time

import numpy as np

from calibration_system.latest_slot import LatestSlot
from .uav_client import MAX_PACKET, SENSOR_CHANNELS, UavStreamClient, freeze


SESSION_MAGIC = b'AGREC\x01'
EVENT = struct.Struct('!dBI')
VEHICLE = 255
TIMED = 128
CAPTURE_OFFSET = struct.Struct('!d')


class SessionRecorder:
    def __init__(self, directory, clock=time.monotonic):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        self._events = queue.Queue(128)
        self._clock = clock
        self._start = clock()
        self._stop = threading.Event()
        self.dropped = 0
        self.error = ''
        self._thread = threading.Thread(target=self._write, name='AirGround recorder', daemon=True)
        self._thread.start()

    def _submit(self, channel, data, when):
        if self._stop.is_set():
            return
        try:
            self._events.put_nowait((max(0., when - self._start), channel, data))
        except queue.Full:
            self.dropped += 1

    def packet(self, channel, payload, when, snapshot=None):
        if snapshot is not None and channel in SENSOR_CHANNELS:
            frame = getattr(snapshot, SENSOR_CHANNELS[channel])
            if frame is not None and frame.clock_synchronized:
                channel |= TIMED
                payload = CAPTURE_OFFSET.pack(frame.capture_monotonic - when) + payload
        self._submit(channel, payload, when)

    def vehicle(self, arrays, metadata, when=None):
        self._submit(VEHICLE, (dict(arrays), metadata), self._clock() if when is None else when)

    def _write(self):
        try:
            with (self.directory / 'events.bin').open('xb') as file:
                file.write(SESSION_MAGIC)
                while not self._stop.is_set() or not self._events.empty():
                    try:
                        when, kind, payload = self._events.get(timeout=.15)
                    except queue.Empty:
                        continue
                    if kind == VEHICLE:
                        arrays, metadata = payload
                        wire = io.BytesIO()
                        np.savez(wire, **arrays, json=np.bytes_(json.dumps(metadata, allow_nan=False)))
                        payload = wire.getvalue()
                    if len(payload) > MAX_PACKET:
                        raise ValueError('录制事件超过大小上限')
                    file.write(EVENT.pack(when, kind, len(payload)))
                    file.write(payload)
        except (ValueError, TypeError, OSError) as error:
            self.error = str(error)
            self._stop.set()

    def close(self):
        self._stop.set()
        self._thread.join(3.)


class ReplayUavClient(UavStreamClient):
    def __init__(self, directory, rate=1., decode_images=True):
        super().__init__(decode_images=decode_images)
        if not .05 <= rate <= 100:
            raise ValueError('无效的回放速率')
        self.directory = Path(directory)
        self.rate = rate
        self.vehicle_latest = LatestSlot()

    def send(self, command):
        if command == 'disconnect':
            self.request_stop()

    def _run(self):
        from dataclasses import replace

        start = time.monotonic()
        last_when = 0.
        error = ''
        try:
            with (self.directory / 'events.bin').open('rb') as file:
                if file.read(len(SESSION_MAGIC)) != SESSION_MAGIC:
                    raise ValueError('无效的空地回放文件')
                while not self._stop.is_set() and (header := file.read(EVENT.size)):
                    if len(header) != EVENT.size:
                        raise ValueError('回放事件帧头截断')
                    relative, channel, length = EVENT.unpack(header)
                    if not 0 <= relative <= 7 * 24 * 3600 or length > MAX_PACKET:
                        raise ValueError('无效的回放事件')
                    payload = file.read(length)
                    if len(payload) != length:
                        raise ValueError('回放事件截断')
                    last_when = max(last_when, relative)
                    stamp = start + last_when / self.rate
                    if self._stop.wait(max(0., stamp - time.monotonic())):
                        break
                    if channel == VEHICLE:
                        with np.load(io.BytesIO(payload), allow_pickle=False) as packet:
                            data = {}
                            for key in packet.files:
                                if key != 'json':
                                    data[key] = packet[key]
                                    data[key].setflags(write=False)
                            self.vehicle_latest.put((stamp, freeze(data), freeze(json.loads(packet['json'].item()))))
                    else:
                        capture = None
                        if channel & TIMED:
                            channel &= ~TIMED
                            if channel not in SENSOR_CHANNELS or length < CAPTURE_OFFSET.size:
                                raise ValueError('无效的回放传感器时序')
                            offset = CAPTURE_OFFSET.unpack_from(payload)[0]
                            if not -3. <= offset <= .05:
                                raise ValueError('无效的回放捕获时间')
                            capture = stamp + offset / self.rate
                            payload = payload[CAPTURE_OFFSET.size:]
                        current = self.latest.read()
                        if channel in SENSOR_CHANNELS and current.state == 'connecting':
                            self.latest.put(replace(current, state='connected'))
                        self._receive(channel, payload, stamp, replay_capture=capture)
        except (ValueError, OSError, KeyError, RuntimeError) as problem:
            error = str(problem)
        self.latest.put(replace(self.latest.read(), state='error' if error else 'disconnect', message=error))
