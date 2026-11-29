"""Owned full-resolution snapshots and a bounded, thread-safe latest slot."""

from dataclasses import dataclass, field
from threading import Lock


@dataclass(frozen=True)
class FrameSnapshot:
    serial: str
    generation: int
    image: object
    info: dict
    host_unix_ns: int
    received_monotonic: float
    settings: dict = field(default_factory=dict)

    @property
    def frame_number(self):
        return self.info["frame_number"]

    @property
    def device_timestamp_raw(self):
        return self.info.get("device_timestamp_raw")

    @property
    def key(self):
        return self.generation, self.info["frame_number"], self.host_unix_ns


class LatestFrame:
    """Readers hold immutable snapshots; publishing replaces, never queues."""

    def __init__(self):
        self._lock = Lock()
        self._frame = None

    def publish(self, frame):
        with self._lock:
            self._frame = frame

    def read(self):
        with self._lock:
            return self._frame

    def clear(self):
        self.publish(None)
