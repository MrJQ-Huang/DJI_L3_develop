"""Bounded, latest-frame binary preview receiver; never calls Qt from a thread."""
import socket
import struct
import tempfile
import threading
from pathlib import Path

import numpy as np


HEADER = struct.Struct("<8sIIIId")
MAGIC = b"AGPCPC01"
MAX_POINTS = 2_000_000


def decode_header(data):
    magic, count, raw, valid, mode, rate = HEADER.unpack(data)
    if magic != MAGIC or count > MAX_POINTS or mode not in (0, 1) or count > valid:
        raise ValueError("Invalid point-cloud preview header")
    return count, {"raw": raw, "valid": valid, "rate": rate,
                   "display_mode": "all" if mode else "preview"}


class PreviewReceiver:
    def __init__(self):
        self._directory = tempfile.TemporaryDirectory(prefix="agps-pc-")
        self.path = str(Path(self._directory.name) / "preview.sock")
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._latest = None
        self._client = None
        self._server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self._server.bind(self.path)
        self._server.listen(1)
        self._server.settimeout(0.1)
        self._thread = threading.Thread(target=self._run, name="lidar-preview", daemon=True)
        self._thread.start()

    def take_latest(self):
        with self._lock:
            result, self._latest = self._latest, None
        return result

    def _read_exact(self, client, size):
        data = bytearray(size)
        view = memoryview(data)
        offset = 0
        while offset < size and not self._stop.is_set():
            try:
                count = client.recv_into(view[offset:])
            except socket.timeout:
                continue
            if not count:
                raise ConnectionError("Preview disconnected")
            offset += count
        if offset != size:
            raise ConnectionError("Preview stopped")
        return data

    def _run(self):
        while not self._stop.is_set():
            try:
                client, _ = self._server.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            self._client = client
            try:
                client.settimeout(0.1)
                while not self._stop.is_set():
                    count, frame = decode_header(self._read_exact(client, HEADER.size))
                    payload = self._read_exact(client, count * 16)
                    points = np.frombuffer(payload, dtype="<f4").reshape(count, 4)
                    points.setflags(write=False)
                    frame["points"] = points
                    with self._lock:
                        self._latest = frame
            except (OSError, ValueError, ConnectionError):
                pass
            finally:
                client.close()
                self._client = None

    def close(self):
        self._stop.set()
        self._server.close()
        client = self._client
        if client is not None:
            try:
                client.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        self._thread.join(timeout=1)
        self._directory.cleanup()
        with self._lock:
            self._latest = None
