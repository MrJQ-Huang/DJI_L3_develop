#!/usr/bin/env python3
"""Read-only sampling of an existing exchange; never opens camera/ROS/SDK devices."""
import argparse
from collections import Counter
from copy import deepcopy
from datetime import datetime, timezone
import hashlib
import io
import json
import math
import os
from pathlib import Path
import queue
import re
import signal
import stat
import sys
import threading
import time
import uuid
import zipfile

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from calibration_system.perception.runtime.exchange import (  # noqa: E402
    CAMERAS, atomic_bytes, atomic_json, read_json, result_matches, validate_request,
)
from calibration_system.perception.runtime.image_header import (  # noqa: E402
    NPY_MAGIC, encoded_image_dimensions, npy_frame_layout,
)

SAMPLING_NOTICE = "Recorded latest-frame samples, NOT original 30 FPS video; unsampled frames are unknown."
SCENARIOS = ("standing", "seated", "walking", "occlusion", "empty", "unknown")


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def local_path(root, value):
    root = Path(root).resolve()
    path = Path(value)
    path = path if path.is_absolute() else root / path
    if path.is_symlink() or not path.resolve().is_relative_to(root):
        raise ValueError("path_outside_root_or_symlink")
    return path


def bounded_read(path, limit):
    # O_NONBLOCK also prevents accidentally waiting on a FIFO. Opening the
    # immutable inode pins it across producer unlink without taking its lock.
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
    with os.fdopen(fd, "rb") as source:
        info = os.fstat(source.fileno())
        if not stat.S_ISREG(info.st_mode) or info.st_size > limit:
            raise ValueError("non_regular_or_oversize_file")
        data = source.read(limit + 1)
    if len(data) > limit:
        raise ValueError("oversize_file")
    return data


def validate_image(data, request, max_pixels):
    if data.startswith(NPY_MAGIC):
        width, height, _ = npy_frame_layout(data)
        extension = ".npy"
    else:
        width, height = encoded_image_dimensions(data)
        extension = ".png" if data.startswith(b"\x89PNG") else ".jpg"
    if width * height > max_pixels or (width, height) != (request["width"], request["height"]):
        raise ValueError("image_dimensions_mismatch")
    if request.get("image_sha256") and sha256(data) != request["image_sha256"]:
        raise ValueError("image_hash_mismatch")
    return extension


def _validated_cloud(payload, limit):
    """Validate one immutable XYZ/optional XYZI archive before allocation.

    Numeric arrays stay separate from JSON. No attributes are filled, scaled,
    filtered or rewritten; record and replay use this same validation path.
    """
    import numpy as np
    if type(limit) is not int or limit < 1 or len(payload) > limit:
        raise ValueError("cloud_archive_size_or_members_invalid")
    with zipfile.ZipFile(io.BytesIO(payload)) as archive:
        members = archive.infolist()
        names = [m.filename for m in members]
        if (len(names) != len(set(names))
                or not {"xyz.npy", "metadata.npy"} <= set(names)
                or set(names) - {"xyz.npy", "metadata.npy", "intensity.npy"}
                or any(m.flag_bits & 1 for m in members)
                or sum(m.file_size for m in members) > limit):
            raise ValueError("cloud_archive_size_or_members_invalid")
        layouts = {}
        for member in members:
            with archive.open(member) as stream:
                version = np.lib.format.read_magic(stream)
                if version == (1, 0):
                    shape, _, dtype = np.lib.format.read_array_header_1_0(stream)
                elif version == (2, 0):
                    shape, _, dtype = np.lib.format.read_array_header_2_0(stream)
                elif version == (3, 0):
                    # Numpy's v3 reader handles its UTF-8 header encoding.
                    shape, _, dtype = np.lib.format._read_array_header(stream, version)
                else:
                    raise ValueError("cloud_array_version_unsupported")
                size = math.prod(shape) * dtype.itemsize
                if (dtype.hasobject or any(dim < 0 for dim in shape)
                        or size != member.file_size - stream.tell()):
                    raise ValueError("cloud_array_layout_or_payload_size_invalid")
                if member.filename == "metadata.npy":
                    if shape != () or dtype.kind not in "US" or size > min(limit, 8 * 1024**2):
                        raise ValueError("cloud_metadata_layout_invalid")
                elif dtype.kind not in "fiu":
                    raise ValueError("cloud_shape_or_dtype_invalid")
                layouts[member.filename] = shape
        xyz_shape = layouts["xyz.npy"]
        if len(xyz_shape) != 2 or xyz_shape[1] != 3:
            raise ValueError("cloud_shape_or_dtype_invalid")
        if "intensity.npy" in layouts and layouts["intensity.npy"] != (xyz_shape[0],):
            raise ValueError("cloud_intensity_shape_or_dtype_invalid")
    with np.load(io.BytesIO(payload), allow_pickle=False) as archive:
        encoded_metadata = archive["metadata"].item()
        if isinstance(encoded_metadata, bytes):
            encoded_metadata = encoded_metadata.decode("utf-8")
        metadata = json.loads(encoded_metadata)
        xyz = archive["xyz"]
        if xyz.ndim != 2 or xyz.shape[1] != 3 or xyz.dtype.kind not in "fiu":
            raise ValueError("cloud_shape_or_dtype_invalid")
        intensity = archive["intensity"] if "intensity" in archive else None
    if (not isinstance(metadata, dict) or type(metadata.get("version")) is not int or metadata["version"] != 1
            or metadata.get("full_resolution") is not True
            or metadata.get("unit") != "m"
            or any(not isinstance(metadata.get(k), str) or not metadata[k]
                   for k in ("lidar_id", "serial", "frame_id", "clock_domain"))):
        raise ValueError("cloud_not_full_or_identity_missing")
    for key in ("timestamp", "timestamp_uncertainty_s"):
        value = metadata.get(key, 0. if key == "timestamp_uncertainty_s" else None)
        if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
            raise ValueError("cloud_time_invalid")
    if "intensity" in metadata:
        raise ValueError("cloud_intensity_must_be_separate_array")
    convention = metadata.get("intensity_convention")
    if intensity is None:
        if convention is not None:
            raise ValueError("cloud_intensity_convention_without_array")
    elif (intensity.ndim != 1 or len(intensity) != len(xyz)
          or intensity.dtype.kind not in "fiu" or convention != "raw_measured"):
        raise ValueError("cloud_intensity_shape_dtype_or_convention_invalid")
    return metadata, xyz, intensity


def cloud_metadata(payload, limit):
    """Return verified metadata; callers retain the original XYZ/XYZI bytes."""
    metadata, xyz, _ = _validated_cloud(payload, limit)
    return dict(metadata, point_count=len(xyz))


class ExchangeReader:
    """Optimistic, bounded reads only: no mkdir, flock, publish or cleanup."""
    def __init__(self, root, *, cloud_root=None, lidars=("AT128", "QT128"),
                 max_pixels=40_000_000, max_file_bytes=64 * 1024**2,
                 max_age_s=5., cloud_delta_s=.1):
        self.root = Path(root).resolve(strict=True)
        self.cloud_root = Path(cloud_root or self.root / "clouds").resolve()
        if (len(lidars) > 16 or len(set(lidars)) != len(lidars)
                or any(not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", x) for x in lidars)):
            raise ValueError("invalid_lidar_name")
        if (max_pixels < 1 or max_file_bytes < 1 or not math.isfinite(max_age_s) or max_age_s <= 0
                or not math.isfinite(cloud_delta_s) or cloud_delta_s <= 0):
            raise ValueError("invalid_read_limits")
        self.lidars, self.max_pixels, self.max_file_bytes = tuple(lidars), max_pixels, max_file_bytes
        self.max_age_s, self.cloud_delta_s = max_age_s, cloud_delta_s

    def request(self, camera):
        if camera not in CAMERAS:
            raise ValueError("invalid_camera")
        return read_json(self.root / "requests" / (camera + ".json"))

    def frame(self, request, *, now):
        validate_request(request, now=now, max_age_s=self.max_age_s, max_pixels=self.max_pixels)
        data = bounded_read(local_path(self.root, request["image_path"]), self.max_file_bytes)
        extension = validate_image(data, request, self.max_pixels)
        return data, extension, self.result(request, now=now)

    def result(self, request, *, now):
        # Match the captured identity, even after requests/camN.json advances.
        result = read_json(self.root / "results" / (request["camera"] + ".json"))
        if not result_matches(result, request, now=now, max_age_s=self.max_age_s,
                              max_pixels=self.max_pixels):
            result = None
        return result

    def cloud(self, lidar, request, *, now):
        """Use authoritative bounded history if present, otherwise legacy NPZ."""
        manifest_path = self.cloud_root / (lidar + ".history.json")
        chosen = None
        history = None
        if manifest_path.exists():
            history = read_json(manifest_path)
            boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
            if (not history or history.get("version") != 1
                    or history.get("schema") != "perception-cloud-history"
                    or history.get("lidar_id") != lidar or history.get("boot_id") != boot
                    or history.get("state") != "running"
                    or not isinstance(history.get("generation"), str)):
                raise ValueError("history_unavailable")
            age = history.get("max_age_s")
            updated = history.get("updated_monotonic")
            if (type(age) not in (int, float) or not 0 < age <= 1
                    or type(updated) not in (int, float) or not -.01 <= now - updated <= age):
                raise ValueError("history_expired")
            entries = history.get("frames")
            if not isinstance(entries, list) or not 1 <= len(entries) <= 8:
                raise ValueError("history_frames_invalid")
            eligible = []
            for entry in entries:
                stamp, uncertainty = entry["timestamp"], entry["timestamp_uncertainty_s"]
                if (entry["clock_domain"] == request["clock_domain"]
                        and uncertainty >= 0 and -.01 <= now - stamp <= age
                        and abs(stamp - request["received_monotonic"]) + uncertainty <= self.cloud_delta_s):
                    eligible.append(entry)
            if not eligible:
                raise ValueError("no_time_matched_cloud")
            chosen = min(eligible, key=lambda e: (abs(e["timestamp"] - request["received_monotonic"]),
                                                   e["timestamp"], e["sequence"]))
            path = local_path(self.cloud_root, chosen["path"])
        else:
            path = local_path(self.cloud_root, lidar + ".npz")
        payload = bounded_read(path, self.max_file_bytes)
        meta = cloud_metadata(payload, self.max_file_bytes)
        if (meta["lidar_id"] != lidar or meta["clock_domain"] != request["clock_domain"]
                or not -.01 <= now - meta["timestamp"] <= self.max_age_s
                or abs(meta["timestamp"] - request["received_monotonic"])
                + meta.get("timestamp_uncertainty_s", 0.) > self.cloud_delta_s):
            raise ValueError("cloud_identity_or_time_mismatch")
        if chosen:
            if sha256(payload) != chosen["sha256"] or any(meta.get(k) != chosen.get(k) for k in (
                    "timestamp", "timestamp_uncertainty_s", "lidar_id", "serial", "frame_id",
                    "clock_domain", "unit", "full_resolution", "point_count")):
                raise ValueError("history_slot_replaced_or_corrupt")
            after = read_json(manifest_path)
            if not after or after.get("state") != "running" or after.get("generation") != history["generation"]:
                raise ValueError("history_generation_changed")
        elif manifest_path.exists():
            raise ValueError("history_started_during_legacy_read")
        return {"metadata": meta, "sha256": sha256(payload), "payload": payload,
                "pairing": "nearest_available_within_time_gate", "history_generation":
                history["generation"] if history else None}


def fingerprint(path):
    if not path:
        return {"status": "unknown"}
    path = Path(path).expanduser().resolve()
    try:
        digest = hashlib.sha256()
        with path.open("rb") as source:
            before = os.fstat(source.fileno())
            for block in iter(lambda: source.read(1024**2), b""):
                digest.update(block)
            after = os.fstat(source.fileno())
        if (before.st_size, before.st_mtime_ns) != (after.st_size, after.st_mtime_ns):
            raise ValueError("artifact_changed_during_hash")
        return {"status": "observed_on_disk", "path": str(path), "sha256": digest.hexdigest(),
                "bytes": after.st_size}
    except (OSError, ValueError) as exc:
        return {"status": "unavailable", "path": str(path), "error": str(exc)}


def provenance(runtime, *, config=None, model=None, calibration=None):
    worker = read_json(Path(runtime) / ".host-worker.json") or {}
    effective = worker.get("identity", {}).get("effective_config", {})
    if config:
        effective = read_json(config)
        if effective is None:
            raise ValueError("config_not_readable_json")
    model = model or effective.get("model")
    calibration = calibration or effective.get("calibration_session")
    session = Path(calibration).expanduser().resolve() if calibration else None
    if session and session.is_dir():
        session = session / "session.json"
    info = {"worker_record": worker or None, "effective_config": effective,
            "config_source": "operator_file" if config else "worker_record_or_unknown",
            "config": fingerprint(config or worker.get("config_snapshot")),
            "model": fingerprint(model), "calibration": fingerprint(session),
            "note": "On-disk versions and worker declarations; not proof of loaded model or human presence."}
    if session:
        info["calibration"]["session_manifest"] = read_json(session)
        try:
            from calibration_system.perception.calibration import load_session
            info["calibration"]["audit"] = load_session(session).audit()
        except (OSError, ValueError, KeyError, TypeError) as exc:
            info["calibration"]["audit_error"] = str(exc)
    return info


class FieldRecorder:
    def __init__(self, reader, output, *, scenario="unknown", presence="unknown", label="",
                 cameras=CAMERAS, queue_size=8, queue_bytes=256 * 1024**2,
                 provenance_info=None, clock=time.monotonic, writer=None,
                 wait_for_result=False, result_timeout_s=2.):
        if scenario not in SCENARIOS or presence not in ("unknown", "present", "absent"):
            raise ValueError("invalid_scenario_or_presence")
        if scenario == "empty" and presence == "present":
            raise ValueError("empty_session_cannot_claim_people")
        if not re.fullmatch(r"[A-Za-z0-9_-]{0,64}", label):
            raise ValueError("label_must_be_simple_filename")
        if (not cameras or any(c not in CAMERAS for c in cameras) or len(set(cameras)) != len(cameras)
                or queue_size < 1 or queue_bytes < 1):
            raise ValueError("invalid_camera_or_queue_limits")
        if not math.isfinite(result_timeout_s) or result_timeout_s <= 0:
            raise ValueError("invalid_result_timeout")
        output = Path(output).expanduser().resolve()
        for protected in (reader.root, reader.cloud_root):
            if output.is_relative_to(protected):
                raise ValueError("recording_output_must_be_outside_live_exchange_and_clouds")
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
        self.directory = output / (f"{scenario}__{presence}__{label or 'session'}__{stamp}__{uuid.uuid4().hex[:8]}")
        self.directory.mkdir(parents=True, exist_ok=False)
        self.reader, self.cameras, self.clock = reader, tuple(cameras), clock
        self.queue = queue.Queue(maxsize=queue_size)
        self.byte_limit, self.pending_bytes = queue_bytes, 0
        self.wait_for_result, self.result_timeout_s = wait_for_result, result_timeout_s
        self.waiting = {}  # One owned snapshot per camera, including ready packets.
        self.guard = threading.Lock()
        self.stats = Counter()
        self.errors = {}
        self.seen = {}
        self.sequence = 0
        self.round = 0
        self.failure = None
        self.closed = False
        self.stop_writer = threading.Event()
        self.manifest = {"schema": "perception-field-recording", "version": 1,
            "session": self.directory.name, "scenario": scenario,
            "scenario_annotation_only": True,
            "presence_annotation": presence, "presence_annotation_source": "operator",
            "presence_verified": False, "sampling_notice": SAMPLING_NOTICE,
            "source": str(reader.root), "cameras": list(cameras), "started_monotonic": clock(),
            "created_utc": stamp, "status": "recording", "provenance": provenance_info or {},
            "limits": {"queue_frames": queue_size, "pending_payload_bytes": queue_bytes,
                       "pending_payload_scope": "waiting_cache_plus_queue_plus_active_writer",
                       "wait_cache_frames_per_camera": 1 if wait_for_result else 0,
                       "result_timeout_s": result_timeout_s,
                       "max_file_bytes": reader.max_file_bytes, "max_pixels": reader.max_pixels,
                       "max_age_s": reader.max_age_s, "cloud_delta_s": reader.cloud_delta_s},
            "drop_policy": ("keep oldest camera snapshot; drop newer observations while its slot is occupied; "
                            "drop completed packet if write queue is full; no source lock or backpressure"
                            if wait_for_result else
                            "drop newest observed frame when queue is full; no source lock or backpressure"),
            "wait_for_result": wait_for_result,
            "unobserved_source_frames": None, "index": "frames.jsonl"}
        atomic_json(self.directory / "manifest.json", self.manifest)
        self.write_packet = writer or self._write_packet
        self.thread = threading.Thread(target=self._writer, name="field-record-writer", daemon=True)
        self.thread.start()

    def _packet_size(self, packet):
        row, image, clouds = packet
        metadata_size = len(json.dumps(row, allow_nan=False).encode())
        metadata_size += sum(len(json.dumps(c["metadata"]).encode()) + 1024 for c in clouds)
        if metadata_size > 8 * 1024**2 - 4096:
            raise ValueError("frame_metadata_too_large")
        return len(image) + sum(len(c["payload"]) for c in clouds) + metadata_size

    def _reserve(self, size):
        with self.guard:
            if self.pending_bytes + size > self.byte_limit:
                self.stats["dropped_byte_limit"] += 1
                return False
            self.pending_bytes += size
        return True

    def _enqueue(self, packet, size, *, block=False):
        try:
            self.queue.put((packet, size), block=block)
            self._count("enqueued")
        except queue.Full:
            with self.guard:
                self.pending_bytes -= size
            self._count("dropped_queue_full")

    def _finish_waiting(self, entry, result, status, now):
        packet, size = entry["packet"], entry["size"]
        row = dict(packet[0], result=result, result_status=status,
                   result_wait=dict(packet[0]["result_wait"], resolved_monotonic=now,
                                    waited_s=max(0., now - packet[0]["sampled_monotonic"])))
        candidate = (row, packet[1], packet[2])
        # Result JSON can grow while waiting. Charge it before retaining it;
        # the admission reserve covers terminal metadata without any result.
        try:
            required = self._packet_size(candidate)
        except ValueError:
            required = self.byte_limit + size + 1
        with self.guard:
            fits = self.pending_bytes + max(0, required - size) <= self.byte_limit
            if fits:
                self.pending_bytes += max(0, required - size)
                entry["size"] = max(size, required)
        if not fits:
            row.update(result=None, result_status="unavailable_result_byte_limit")
            self._count("dropped_result_byte_limit")
        entry["packet"] = candidate
        entry["ready"] = True
        self._count("wait_" + row["result_status"])

    def _resolve_waiting(self, *, shutdown=False):
        for entry in self.waiting.values():
            if entry["ready"]:
                continue
            now = self.clock()
            row = entry["packet"][0]
            if now >= row["result_wait"]["deadline_monotonic"]:
                self._finish_waiting(entry, None, "unavailable_timeout", now)
                continue
            result = self.reader.result(row["request"], now=now)
            if result is not None:
                self._finish_waiting(entry, result,
                                     "matched_error" if result["error"] is not None else "matched", now)
            elif shutdown:
                self._finish_waiting(entry, None, "unavailable_shutdown", now)

    def _drain_waiting(self, *, block=False):
        # Replay requires capture order globally, including across cameras.
        # Ready packets stay in their single camera slot behind an older wait;
        # that wait's deadline bounds this delay without blocking collection.
        for camera, entry in sorted(self.waiting.items(), key=lambda item: item[1]["packet"][0]["sequence"]):
            if not entry["ready"]:
                break
            del self.waiting[camera]
            self._enqueue(entry["packet"], entry["size"], block=block)

    def _count(self, name, amount=1):
        with self.guard:
            self.stats[name] += amount

    def _write_packet(self, packet):
        row, image, clouds = packet
        stem = f"frames/{row['sequence']:08d}-{row['request']['camera']}"
        image_path = stem + row.pop("extension")
        atomic_bytes(self.directory / image_path, image)
        row["image"] = {"path": image_path, "sha256": sha256(image), "bytes": len(image)}
        row["clouds"] = []
        for cloud in clouds:
            path = "clouds/" + cloud["sha256"] + ".npz"
            if not (self.directory / path).exists():
                atomic_bytes(self.directory / path, cloud["payload"])
            row["clouds"].append({k: v for k, v in cloud.items() if k != "payload"} | {"path": path})
        metadata_path = stem + ".json"
        metadata_bytes = json.dumps(row, ensure_ascii=False, allow_nan=False).encode()
        atomic_bytes(self.directory / metadata_path, metadata_bytes)
        # An index entry commits a fully written frame. Orphans after a crash
        # are ignored; a truncated final JSONL line is reported by replay.
        with (self.directory / "frames.jsonl").open("ab") as index:
            index.write((json.dumps({"sequence": row["sequence"], "metadata": metadata_path,
                                     "sha256": sha256(metadata_bytes)}) + "\n").encode())
            index.flush()
            os.fsync(index.fileno())

    def _writer(self):
        while not self.stop_writer.is_set() or not self.queue.empty():
            try:
                packet, size = self.queue.get(timeout=.05)
            except queue.Empty:
                continue
            try:
                if self.failure:
                    self._count("dropped_writer_failed")
                else:
                    try:
                        self.write_packet(packet)
                        self._count("saved")
                        self._count("saved_" + packet[0]["request"]["camera"])
                    except Exception as exc:
                        self.failure = f"{type(exc).__name__}: {exc}"
                        self._count("dropped_write_error")
            finally:
                with self.guard:
                    self.pending_bytes -= size
                    del packet  # Do not retain an uncharged payload while waiting for the next task.
                self.queue.task_done()

    def poll(self):
        if self.closed:
            raise RuntimeError("recorder_closed")
        if self.failure:
            raise RuntimeError(self.failure)
        if self.wait_for_result:
            self._resolve_waiting()
            self._drain_waiting()
        # Rotate priority under sustained overload so cam1 does not always win.
        cameras = self.cameras[self.round:] + self.cameras[:self.round]
        self.round = (self.round + 1) % len(self.cameras)
        for camera in cameras:
            request = self.reader.request(camera)
            if request is None:
                self._count("poll_missing_" + camera)
                continue
            now = self.clock()
            try:
                if self.wait_for_result:
                    request = deepcopy(request)  # Private snapshot; never refreshed from current request.
                    cached = self.waiting.get(camera)
                    if cached and all(request.get(k) == cached["packet"][0]["request"][k]
                                      for k in ("serial", "generation", "frame_id")):
                        continue  # Polling a cached frame is not another observation/drop.
                validate_request(request, now=now, max_age_s=self.reader.max_age_s,
                                 max_pixels=self.reader.max_pixels)
                if request["camera"] != camera:
                    raise ValueError("camera_directory_mismatch")
                identity = tuple(request[k] for k in ("serial", "generation", "frame_id"))
                previous = self.seen.get(camera)
                if previous and (identity == previous[0] or request["received_monotonic"] <= previous[1]):
                    self._count("poll_duplicate_or_out_of_order")
                    continue
                self.seen[camera] = (identity, request["received_monotonic"])
                self._count("observed_unique")
                if self.wait_for_result and camera in self.waiting:
                    self._count("dropped_wait_cache_busy")
                    continue
                if not self.wait_for_result and self.queue.full():
                    self._count("dropped_queue_full")
                    continue
                image, extension, result = self.reader.frame(request, now=now)
                clouds, cloud_errors = [], {}
                for lidar in self.reader.lidars:
                    try:
                        clouds.append(self.reader.cloud(lidar, request, now=self.clock()))
                    except (OSError, ValueError, TypeError, KeyError, zipfile.BadZipFile) as exc:
                        cloud_errors[lidar] = f"{type(exc).__name__}: {exc}"[:500]
                        self._count("cloud_unavailable_" + lidar)
                self.sequence += 1
                worker = read_json(self.reader.root / ".host-worker.json") or {}
                row = {"version": 1, "sequence": self.sequence, "request": request,
                       "sampled_monotonic": now, "sampled_unix": time.time(),
                       "result": result, "result_status": "matched" if result else "unavailable_at_sample",
                       "worker_identity_sha256": worker.get("identity_sha256"),
                       "settings": read_json(self.reader.root / "settings.json"),
                       "cloud_errors": cloud_errors, "extension": extension,
                       "presence_verified": False}
                packet = (row, image, clouds)
                if self.wait_for_result:
                    row.update(result=None, result_status="pending_result")
                    row["result_wait"] = {"started_monotonic": now,
                        "available_at_sample": result is not None,
                        "deadline_monotonic": min(now + self.result_timeout_s,
                                                  request["received_monotonic"] + self.reader.max_age_s)}
                    # Space for the eventual terminal status/timing, even if
                    # the result itself cannot fit in the shared byte budget.
                    size = self._packet_size(packet) + 4096
                    if not self._reserve(size):
                        continue
                    entry = {"packet": packet, "size": size, "ready": False}
                    self.waiting[camera] = entry
                    self._count("wait_cached")
                    if result is not None:
                        self._finish_waiting(entry, result,
                                             "matched_error" if result["error"] is not None else "matched",
                                             self.clock())
                else:
                    size = self._packet_size(packet)
                    if self._reserve(size):
                        self._enqueue(packet, size)
            except (OSError, ValueError, KeyError, TypeError) as exc:
                self._count("dropped_invalid_or_raced")
                self.errors[camera] = f"{type(exc).__name__}: {exc}"[:500]
        if self.wait_for_result:
            self._drain_waiting()

    def close(self):
        if not self.closed:
            self.closed = True
            self.manifest["pending_at_shutdown"] = [
                {"sequence": entry["packet"][0]["sequence"],
                 "request_id": entry["packet"][0]["request"]["request_id"],
                 "camera": camera, "ready": entry["ready"], "reserved_bytes": entry["size"]}
                for camera, entry in self.waiting.items()]
            if self.wait_for_result:
                self._resolve_waiting(shutdown=True)  # One last check, never wait for inference.
                self._drain_waiting(block=True)  # Shutdown may drain disk, as for the legacy queue.
            self.stop_writer.set()
            self.thread.join()  # Drain only at shutdown, never on the sampling path.
            self.manifest.update(status="failed" if self.failure else "complete",
                                 ended_monotonic=self.clock(), stats=dict(self.stats),
                                 last_read_errors=self.errors, write_error=self.failure)
            atomic_json(self.directory / "manifest.json", self.manifest)
        return self.manifest


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("must be finite and positive")
    return number


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exchange", required=True)
    parser.add_argument("--output", required=True, help="Session parent outside exchange")
    parser.add_argument("--scenario", choices=SCENARIOS, default="unknown")
    parser.add_argument("--presence", choices=("unknown", "present", "absent"), default="unknown")
    parser.add_argument("--label", default="")
    parser.add_argument("--cameras", nargs="+", choices=CAMERAS, default=list(CAMERAS))
    parser.add_argument("--duration", type=positive, default=60.)
    parser.add_argument("--sample-hz", type=positive, default=2., help="Maximum polling rounds/sec, not camera FPS")
    parser.add_argument("--queue-frames", type=int, default=8)
    parser.add_argument("--queue-mib", type=positive, default=256.)
    parser.add_argument("--wait-for-result", action="store_true",
                        help="Cache one snapshot/camera and match late results without blocking polling")
    parser.add_argument("--result-timeout-s", type=positive, default=2.,
                        help="Maximum result wait, also bounded by --max-age-s (default: 2)")
    parser.add_argument("--max-file-mib", type=positive, default=64.)
    parser.add_argument("--max-pixels", type=int, default=40_000_000)
    parser.add_argument("--max-age-s", type=positive, default=5.)
    parser.add_argument("--cloud-delta-s", type=positive, default=.1)
    parser.add_argument("--cloud-root")
    parser.add_argument("--lidars", nargs="*", default=["AT128", "QT128"])
    parser.add_argument("--config")
    parser.add_argument("--model")
    parser.add_argument("--calibration-session")
    args = parser.parse_args(argv)
    if args.max_pixels < 1 or args.queue_frames < 1:
        parser.error("max-pixels and queue-frames must be positive")
    version = provenance(args.exchange, config=args.config, model=args.model, calibration=args.calibration_session)
    reader = ExchangeReader(args.exchange, cloud_root=args.cloud_root or version["effective_config"].get("lidar_runtime_dir"),
                            lidars=args.lidars, max_pixels=args.max_pixels,
                            max_file_bytes=int(args.max_file_mib * 1024**2),
                            max_age_s=args.max_age_s, cloud_delta_s=args.cloud_delta_s)
    recorder = FieldRecorder(reader, args.output, scenario=args.scenario, presence=args.presence,
                             label=args.label, cameras=args.cameras, queue_size=args.queue_frames,
                             queue_bytes=int(args.queue_mib * 1024**2), provenance_info=version,
                             wait_for_result=args.wait_for_result, result_timeout_s=args.result_timeout_s)
    recorder.manifest["requested_sample_hz"] = args.sample_hz
    atomic_json(recorder.directory / "manifest.json", recorder.manifest)
    stop = threading.Event()
    handlers = {sig: signal.signal(sig, lambda *_: stop.set()) for sig in (signal.SIGINT, signal.SIGTERM)}
    print(str(recorder.directory), flush=True)
    print(SAMPLING_NOTICE, file=sys.stderr)
    deadline = time.monotonic() + args.duration
    try:
        while not stop.is_set() and time.monotonic() < deadline:
            started = time.monotonic()
            recorder.poll()
            stop.wait(max(0., min(1 / args.sample_hz - (time.monotonic() - started), deadline - time.monotonic())))
    except BaseException as exc:
        recorder.failure = recorder.failure or f"{type(exc).__name__}: {exc}"
        raise
    finally:
        try:
            recorder.manifest["provenance_end"] = provenance(
                args.exchange, config=args.config, model=args.model, calibration=args.calibration_session)
            recorder.manifest["provenance_changed"] = version != recorder.manifest["provenance_end"]
        except Exception as exc:
            recorder.manifest["provenance_end_error"] = f"{type(exc).__name__}: {exc}"
            recorder.manifest["provenance_changed"] = None
        finally:
            try:
                recorder.close()
            finally:
                for sig, handler in handlers.items():
                    signal.signal(sig, handler)
    print(json.dumps(recorder.manifest["stats"], ensure_ascii=False))
    return 1 if recorder.failure else (0 if recorder.stats["saved"] else 2)


if __name__ == "__main__":
    raise SystemExit(main())
