"""Thread-safe exchange for immutable, replaceable snapshots."""

from __future__ import annotations

from threading import Lock


class LatestSlot:
    def __init__(self):
        self._lock = Lock()
        self._value = None

    def put(self, value):
        with self._lock:
            self._value = value

    def read(self):
        with self._lock:
            return self._value
