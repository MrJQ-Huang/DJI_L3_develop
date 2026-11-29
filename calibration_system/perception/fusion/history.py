"""Bounded complete-cloud history with atomic manifests and race-safe reads."""
import fcntl
import hashlib
import io
import json
import math
import os
from pathlib import Path
import re
import tempfile
import time
import uuid
import zipfile

import numpy as np

from .inputs import cloud_bytes, load_cloud, validate_intensity

MAX_HISTORY_FRAMES = 8
MAX_HISTORY_AGE_S = 1.0


class CloudHistoryError(ValueError):
    """Invalid/corrupt history; callers must not fall back to an unchecked frame."""


def _lidar_name(lidar_id):
    if not isinstance(lidar_id, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", lidar_id):
        raise CloudHistoryError("history_lidar_id_invalid")
    return lidar_id


def history_manifest_path(directory, lidar_id):
    return Path(directory) / (_lidar_name(lidar_id) + ".history.json")


def _boot_id():
    return Path("/proc/sys/kernel/random/boot_id").read_text().strip()


def _atomic(path, payload):
    fd, temporary = tempfile.mkstemp(prefix="." + path.name + ".", suffix=".tmp", dir=path.parent)
    try:
        with os.fdopen(fd, "wb") as stream:
            stream.write(payload)
            stream.flush()
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def _finite_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


class CloudHistoryWriter:
    """Single writer, at most 8 distinct full frames spanning at most 1 second.

    publish/cloud_bytes does not decimate. Each slot is replaced before its
    manifest reference; SHA256 binds old manifest references to old content.
    A reader seeing a slot overwrite retries against a new manifest.
    """
    def __init__(self, directory, lidar_id, *, capacity=8, max_age_s=1.0,
                 generation=None, clock=time.monotonic):
        if type(capacity) is not int or not 1 <= capacity <= MAX_HISTORY_FRAMES:
            raise CloudHistoryError("history_capacity_invalid")
        if not _finite_number(max_age_s) or not 0 < max_age_s <= MAX_HISTORY_AGE_S:
            raise CloudHistoryError("history_max_age_invalid")
        self.directory = Path(directory)
        self.lidar_id = _lidar_name(lidar_id)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.path = history_manifest_path(self.directory, lidar_id)
        self.capacity, self.max_age_s, self.clock = capacity, max_age_s, clock
        self.generation = generation or uuid.uuid4().hex
        self._lock = (self.directory / ("." + lidar_id + ".history.lock")).open("a+b")
        self._closed = False
        self._sequence = 0
        self._last_timestamp = None
        self._identity = None
        self._entries = []
        self._boot = _boot_id()
        try:
            fcntl.flock(self._lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self._manifest("waiting")  # Invalidate any previous run immediately.
        except Exception:
            self._lock.close()
            raise

    def _manifest(self, state):
        value = {"version": 1, "schema": "perception-cloud-history", "lidar_id": self.lidar_id,
                 "generation": self.generation, "boot_id": self._boot, "state": state,
                 "capacity": self.capacity, "max_age_s": self.max_age_s,
                 "updated_monotonic": self.clock(), "sequence": self._sequence,
                 "frames": self._entries}
        _atomic(self.path, (json.dumps(value, allow_nan=False) + "\n").encode())

    def publish(self, cloud):
        return self.publish_payload(cloud_bytes(cloud))

    def publish_payload(self, payload):
        if self._closed:
            raise CloudHistoryError("history_writer_closed")
        # Validate one immutable complete payload, never trust a preview label.
        with np.load(io.BytesIO(payload), allow_pickle=False) as archive:
            metadata = json.loads(str(archive["metadata"].item()))
            xyz = archive["xyz"]
            if xyz.ndim != 2 or xyz.shape[1] != 3:
                raise CloudHistoryError("history_cloud_shape_invalid")
            count = len(xyz)
            if "intensity" in metadata:
                raise CloudHistoryError("history_intensity_must_be_separate_array")
            validate_intensity(archive["intensity"] if "intensity" in archive else None,
                               count, metadata.get("intensity_convention"))
        stamp, uncertainty = metadata.get("timestamp"), metadata.get("timestamp_uncertainty_s", 0.)
        identity = tuple(metadata.get(k) for k in ("lidar_id", "serial", "frame_id", "clock_domain", "unit"))
        if (metadata.get("version") != 1 or metadata.get("lidar_id") != self.lidar_id
                or metadata.get("full_resolution") is not True or metadata.get("unit") != "m"
                or metadata.get("clock_domain") != "host_monotonic"
                or not metadata.get("serial") or not metadata.get("frame_id")
                or not _finite_number(stamp) or not _finite_number(uncertainty) or uncertainty < 0):
            raise CloudHistoryError("history_cloud_identity_or_time_invalid")
        now = self.clock()
        if stamp > now + .01 or now - stamp > self.max_age_s:
            raise CloudHistoryError("history_cloud_stale_or_future")
        if self._last_timestamp is not None and stamp <= self._last_timestamp:
            raise CloudHistoryError("history_non_increasing_timestamp")
        if self._identity is not None and identity != self._identity:
            raise CloudHistoryError("history_identity_changed_requires_new_writer")
        sequence = self._sequence + 1
        slot = (sequence - 1) % self.capacity
        name = f"{self.lidar_id}.slot{slot}.npz"
        entry = {"sequence": sequence, "slot": slot, "path": name,
                 "sha256": hashlib.sha256(payload).hexdigest(), "timestamp": stamp,
                 "timestamp_uncertainty_s": uncertainty, "point_count": count,
                 **{k: metadata[k] for k in ("lidar_id", "serial", "frame_id", "clock_domain", "unit", "full_resolution")}}
        _atomic(self.directory / name, payload)
        self._entries = [e for e in self._entries if e["slot"] != slot
                         and stamp - e["timestamp"] <= self.max_age_s
                         and now - e["timestamp"] <= self.max_age_s]
        self._entries.append(entry)
        self._sequence, self._last_timestamp, self._identity = sequence, stamp, identity
        self._manifest("running")
        return entry

    def close(self):
        if not self._closed:
            try:
                self._manifest("stopped")
            finally:
                self._closed = True
                self._lock.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


def _read_manifest(path, lidar_id, now):
    data = json.loads(path.read_text())
    if not isinstance(data, dict):
        raise CloudHistoryError("history_manifest_invalid")
    if (data.get("version") != 1 or data.get("schema") != "perception-cloud-history"
            or data.get("lidar_id") != lidar_id or not isinstance(data.get("generation"), str)
            or not data["generation"] or type(data.get("capacity")) is not int
            or not 1 <= data["capacity"] <= MAX_HISTORY_FRAMES
            or not _finite_number(data.get("max_age_s")) or not 0 < data["max_age_s"] <= MAX_HISTORY_AGE_S
            or not _finite_number(data.get("updated_monotonic"))
            or not isinstance(data.get("frames"), list) or len(data["frames"]) > data["capacity"]):
        raise CloudHistoryError("history_manifest_invalid")
    if (data.get("state") != "running" or data.get("boot_id") != _boot_id()
            or now - data["updated_monotonic"] > data["max_age_s"]
            or data["updated_monotonic"] > now + .01):
        return None
    slots, sequences, stamps = set(), set(), []
    for entry in data["frames"]:
        if not isinstance(entry, dict):
            raise CloudHistoryError("history_entry_invalid")
        slot, seq = entry.get("slot"), entry.get("sequence")
        if (type(slot) is not int or not 0 <= slot < data["capacity"] or slot in slots
                or type(seq) is not int or seq <= 0 or seq in sequences
                or entry.get("path") != f"{lidar_id}.slot{slot}.npz"
                or not _finite_number(entry.get("timestamp"))
                or not _finite_number(entry.get("timestamp_uncertainty_s"))
                or entry["timestamp_uncertainty_s"] < 0
                or entry.get("lidar_id") != lidar_id or entry.get("clock_domain") != "host_monotonic"
                or entry.get("unit") != "m" or entry.get("full_resolution") is not True
                or not isinstance(entry.get("serial"), str) or not entry["serial"]
                or not isinstance(entry.get("frame_id"), str) or not entry["frame_id"]
                or type(entry.get("point_count")) is not int or entry["point_count"] < 0
                or not isinstance(entry.get("sha256"), str) or not re.fullmatch(r"[0-9a-f]{64}", entry["sha256"])):
            raise CloudHistoryError("history_entry_invalid")
        slots.add(slot)
        sequences.add(seq)
        stamps.append(entry["timestamp"])
    if stamps and (max(stamps) - min(stamps) > data["max_age_s"] or any(a >= b for a, b in zip(stamps, stamps[1:]))):
        raise CloudHistoryError("history_time_span_invalid")
    if (type(data.get("sequence")) is not int or not sequences
            or data["sequence"] != max(sequences)
            or any(a["sequence"] >= b["sequence"] for a, b in zip(data["frames"], data["frames"][1:]))):
        raise CloudHistoryError("history_sequence_invalid")
    return data


def load_nearest_cloud(directory, lidar_id, *, timestamp, clock_domain="host_monotonic",
                       max_time_delta_s=.10, now=None):
    """Load ONE full frame nearest the image time, never nearest inference time.

    None: absent/waiting/stopped/expired history or no frame within the unchanged
    time gate. CloudHistoryError: corrupt/invalid or repeatedly raced storage.
    Only fall back to legacy latest files when the manifest does not exist.
    """
    directory = Path(directory)
    path = history_manifest_path(directory, lidar_id)
    if not _finite_number(timestamp) or not _finite_number(max_time_delta_s) or max_time_delta_s <= 0:
        raise CloudHistoryError("history_request_time_invalid")
    if clock_domain != "host_monotonic":
        return None
    if now is not None and not _finite_number(now):
        raise CloudHistoryError("history_now_invalid")
    for attempt in range(2):
        current = time.monotonic() if now is None else now
        try:
            data = _read_manifest(path, lidar_id, current)
            if data is None:
                return None
            eligible = [e for e in data["frames"] if e["clock_domain"] == clock_domain
                        and -.01 <= current - e["timestamp"] <= data["max_age_s"]
                        and abs(e["timestamp"] - timestamp) + e["timestamp_uncertainty_s"] <= max_time_delta_s]
            if not eligible:
                return None
            # Deterministic tie: earlier timestamp, then sequence.
            chosen = min(eligible, key=lambda e: (abs(e["timestamp"] - timestamp), e["timestamp"], e["sequence"]))
            slot_path = directory / chosen["path"]
            if slot_path.is_symlink():
                raise CloudHistoryError("history_slot_symlink_forbidden")
            payload = slot_path.read_bytes()
            if hashlib.sha256(payload).hexdigest() != chosen["sha256"]:
                if not attempt:
                    continue
                raise CloudHistoryError("history_slot_overwritten_or_corrupt")
            cloud = load_cloud(io.BytesIO(payload))
            for key in ("timestamp", "timestamp_uncertainty_s", "lidar_id", "serial", "frame_id", "clock_domain", "unit", "full_resolution"):
                if getattr(cloud, key) != chosen.get(key):
                    raise CloudHistoryError("history_slot_metadata_mismatch:" + key)
            if len(cloud.xyz) != chosen.get("point_count"):
                raise CloudHistoryError("history_slot_point_count_mismatch")
            # Publication may advance normally. A restart/stop must not reuse the
            # previous generation's cloud, even at an identical timestamp.
            after_time = time.monotonic() if now is None else now
            after = _read_manifest(path, lidar_id, after_time)
            if after is None:
                return None
            if after["generation"] != data["generation"]:
                continue
            if not -.01 <= after_time - cloud.timestamp <= after["max_age_s"]:
                return None
            return cloud
        except FileNotFoundError:
            if not path.exists():
                return None
            if attempt:
                raise CloudHistoryError("history_slot_missing")
        except CloudHistoryError:
            raise
        except (OSError, ValueError, KeyError, TypeError, EOFError, zipfile.BadZipFile) as exc:
            raise CloudHistoryError("history_read_failed:" + str(exc)) from exc
    return None
