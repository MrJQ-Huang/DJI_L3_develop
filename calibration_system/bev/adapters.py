"""Bounded readers of existing camera requests and complete cloud payloads."""
from contextlib import contextmanager
from dataclasses import dataclass
import fcntl
import hashlib
import io
import json
from pathlib import Path
import zipfile
import uuid

import numpy as np

from ..perception.runtime.exchange import LatestFrameExchange, atomic_json, read_json, validate_request
from ..perception.runtime.image_header import NPY_MAGIC, encoded_image_dimensions, npy_frame_layout
from ..perception.fusion.inputs import validate_intensity
from .protocol import Unavailable, bounded_bytes, finite, local_path, read_object, validate_control

SUCCESSOR_PROTOCOL = 'bev-latest-successor-v1'


class SuccessorExchange(LatestFrameExchange):
    """Producer commit guard, serialized with the consumer's acquisition claim.

    Encoding happens before the lock. The request and claim are checked again
    under the lock before any transient input file is replaced.
    """
    def publish_latest(self, image, *, runtime, selection, worker_id, producer_id,
                       expected, claim_id, offered_monotonic, **kwargs):
        is_current = kwargs.pop('is_current', None)
        self._commit = dict(runtime=Path(runtime), selection=selection, worker_id=worker_id,
                            producer_id=producer_id, expected=expected, claim_id=claim_id,
                            offered_monotonic=offered_monotonic, is_current=is_current)
        try:
            return self.publish(image, **kwargs)
        finally:
            self._commit = None

    def validate(self, request, now=None):
        super().validate(request, now)
        context = getattr(self, '_commit', None)
        if context is not None:
            request['pipeline'] = dict(protocol=SUCCESSOR_PROTOCOL,
                producer_id=context['producer_id'], worker_id=context['worker_id'], selection=context['selection'],
                offered_monotonic=context['offered_monotonic'], published_monotonic=self._now())

    @contextmanager
    def locked(self, camera):
        with super().locked(camera) as folder:
            c = getattr(self, '_commit', None)
            if c is not None:
                if c['is_current'] is not None and not c['is_current']():
                    raise Unavailable('waiting_input', 'successor_local_epoch_changed')
                claim = read_json(c['runtime']/'input-claim.json') or {}
                status = read_json(c['runtime']/'status.json') or {}
                capability = status.get('capabilities', {}).get('latest_successor', {})
                if (self.peek(camera) != c['expected'] or claim.get('claim_id') != c['claim_id'] or
                        capability != dict(protocol=SUCCESSOR_PROTOCOL, worker_id=c['worker_id']) or
                        validate_control(read_object(c['runtime']/'control.json')) != c['selection']):
                    raise Unavailable('waiting_input', 'successor_publication_raced_claim_or_selection')
                if c['expected'] is not None and c['expected'].get('pipeline', {}).get('producer_id') != c['producer_id']:
                    stamp = c['expected'].get('received_monotonic')
                    if not finite(stamp) or self._now()-stamp <= self.max_age_s:
                        raise Unavailable('waiting_input', 'successor_foreign_producer')
            yield folder
            if c is not None:
                committed = self.peek(camera)
                atomic_json(c['runtime']/'input-publication.json', dict(version=1,
                    protocol=SUCCESSOR_PROTOCOL, producer_id=c['producer_id'],
                    request_id=committed['request_id'], image_sha256=committed['image_sha256'],
                    publish_committed_monotonic=self._now()), durable=False)


def clear_claim(runtime, *, folder=None, worker_id=None, producer_id=None, claim_id=None):
    """Remove only this owner's transient claim, using the camera IPC lock."""
    runtime = Path(runtime)
    folder = Path(folder) if folder is not None else runtime/'frames'/'cam1'
    path = runtime/'input-claim.json'
    if not path.exists():
        return True
    try:
        with (Path(folder)/'.lock').open('a+b') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            claim = read_json(path) or {}
            if ((worker_id is None or claim.get('worker_id') == worker_id) and
                    (producer_id is None or claim.get('producer_id') == producer_id) and
                    (claim_id is None or claim.get('claim_id') == claim_id)):
                path.unlink(missing_ok=True)
        return True
    except (OSError, ValueError, TypeError):
        return False


class _NonblockingExchange(LatestFrameExchange):
    @contextmanager
    def locked(self, camera):
        with (self.folder(camera) / ".lock").open("a+b") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise Unavailable("waiting_input", "camera_exchange_busy") from exc
            try:
                yield self.folder(camera)
            finally:
                fcntl.flock(lock, fcntl.LOCK_UN)


def decode_image(payload, request, config):
    if payload.startswith(NPY_MAGIC):
        width, height, offset = npy_frame_layout(payload)
    else:
        width, height = encoded_image_dimensions(payload)
        offset = None
    if (width * height > config.max_pixels or width != request["width"] or height != request["height"]):
        raise ValueError("recorded_image_dimensions_mismatch")
    if request.get("image_sha256") and hashlib.sha256(payload).hexdigest() != request["image_sha256"]:
        raise ValueError("recorded_request_image_hash_mismatch")
    if offset is not None:
        return np.frombuffer(payload, np.uint8, offset=offset).reshape(height, width, 3)
    import cv2
    image = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    if image is None or image.shape != (height, width, 3):
        raise ValueError("recorded_image_decode_failed")
    return image


def cloud_payload(payload, config):
    """Inspect NPZ and NPY headers before numpy allocates any array."""
    with zipfile.ZipFile(io.BytesIO(payload)) as archive:
        members = archive.infolist()
        names = [m.filename for m in members]
        if (len(names) != len(set(names)) or set(names) - {"xyz.npy", "metadata.npy", "intensity.npy"}
                or not {"xyz.npy", "metadata.npy"} <= set(names)
                or sum(m.file_size for m in members) > config.max_file_bytes):
            raise ValueError("cloud_archive_members_or_budget_invalid")
        for member in members:
            with archive.open(member) as stream:
                version = np.lib.format.read_magic(stream)
                if version not in ((1, 0), (2, 0)):
                    raise ValueError("unsupported_cloud_array_version")
                reader = np.lib.format.read_array_header_1_0 if version == (1, 0) else np.lib.format.read_array_header_2_0
                shape, fortran, dtype = reader(stream)
                if dtype.hasobject or fortran or len(shape) > 2:
                    raise ValueError("cloud_array_layout_invalid")
                size = dtype.itemsize
                for dim in shape:
                    size *= dim
                if size != member.file_size - stream.tell():
                    raise ValueError("cloud_array_payload_size_mismatch")
                if member.filename == "metadata.npy":
                    if shape != () or dtype.kind not in "US" or size > 1024 * 1024:
                        raise ValueError("cloud_metadata_layout_invalid")
                elif (dtype.kind not in "fiu" or dtype.itemsize not in (1, 2, 4, 8)
                      or not shape or not 0 <= shape[0] <= config.max_points
                      or (member.filename == "xyz.npy" and (len(shape) != 2 or shape[1] != 3
                                                           or dtype.kind != "f" or dtype.itemsize not in (4, 8)))
                      or (member.filename == "intensity.npy" and len(shape) != 1)):
                    raise ValueError("cloud_points_layout_invalid")
    with np.load(io.BytesIO(payload), allow_pickle=False) as archive:
        metadata = json.loads(str(archive["metadata"].item()))
        xyz = archive["xyz"]
        intensity = archive["intensity"] if "intensity" in archive else None
    if (not isinstance(metadata, dict) or metadata.get("version") != 1
            or metadata.get("full_resolution") is not True or metadata.get("unit") != "m"
            or any(not isinstance(metadata.get(k), str) or not metadata[k]
                   for k in ("lidar_id", "serial", "frame_id", "clock_domain"))
            or not finite(metadata.get("timestamp")) or metadata["timestamp"] < 0
            or not finite(metadata.get("timestamp_uncertainty_s", 0))
            or metadata.get("timestamp_uncertainty_s", 0) < 0):
        raise ValueError("cloud_identity_or_timing_invalid")
    if "intensity" in metadata:
        raise ValueError("cloud_intensity_must_be_separate_array")
    validate_intensity(intensity, len(xyz), metadata.get("intensity_convention"))
    return metadata, xyz, intensity


@dataclass
class SensorFrame:
    request: dict
    image_bgr: np.ndarray
    metadata: dict
    xyz: np.ndarray
    intensity: np.ndarray | None
    cloud_identity: dict
    source: str
    provenance: dict

    @property
    def key(self):
        return (self.source, self.request["request_id"], self.request["serial"], self.request["generation"],
                self.cloud_identity.get("generation"), self.metadata["timestamp"],
                self.cloud_identity["sha256"])


class Inputs:
    def __init__(self, config, clock):
        self.config, self.clock = config, clock
        self.exchange = None

    def _history(self, now):
        c = self.config
        path = Path(c.clouds) / (c.lidar_id + ".history.json")
        h = read_object(path)
        if (h.get("version") != 1 or h.get("schema") != "perception-cloud-history"
                or h.get("lidar_id") != c.lidar_id or not isinstance(h.get("generation"), str) or not h["generation"]
                or type(h.get("capacity")) is not int or not 1 <= h["capacity"] <= 8
                or not isinstance(h.get("frames"), list) or len(h["frames"]) > h["capacity"]
                or not finite(h.get("max_age_s")) or not 0 < h["max_age_s"] <= 1
                or not finite(h.get("updated_monotonic"))):
            raise ValueError("cloud_history_invalid")
        if (h.get("state") != "running" or h.get("boot_id") != Path("/proc/sys/kernel/random/boot_id").read_text().strip()
                or not -c.future_tolerance_s <= now - h["updated_monotonic"] <= min(c.max_age_s, h["max_age_s"])):
            raise Unavailable("waiting_input", "cloud_history_stopped_stale_or_other_boot")
        return h

    def live(self):
        c, now = self.config, self.clock()
        if self.exchange is None:
            self.exchange = _NonblockingExchange(c.exchange, max_age_s=c.max_age_s,
                                                future_tolerance_s=c.future_tolerance_s,
                                                max_pixels=c.max_pixels, clock=self.clock)
        # snapshot() checks encoded dimensions, SHA and exact camera identity.
        try:
            shot = self.exchange.snapshot("cam1")
        except Unavailable:
            raise
        except FileNotFoundError as exc:
            raise Unavailable("waiting_input", "camera_payload_missing_or_superseded") from exc
        except ValueError as exc:
            state = "waiting_input" if "Stale or future" in str(exc) else "needs_input"
            raise Unavailable(state, "camera_request_invalid:" + str(exc)) from exc
        if shot is None:
            raise Unavailable("waiting_input", "cam1_request_missing_or_superseded")
        request, image = shot
        acquired_camera = self.clock()
        try:
            h = self._history(now)
        except FileNotFoundError as exc:
            raise Unavailable("waiting_input", "cloud_history_missing") from exc
        candidates = []
        for e in h["frames"]:
            if (not isinstance(e, dict) or type(e.get("slot")) is not int or not 0 <= e["slot"] < h["capacity"]
                    or e.get("path") != f"{c.lidar_id}.slot{e['slot']}.npz"
                    or not finite(e.get("timestamp")) or not finite(e.get("timestamp_uncertainty_s"))
                    or e["timestamp_uncertainty_s"] < 0 or e.get("clock_domain") != request["clock_domain"]):
                raise ValueError("cloud_history_entry_invalid")
            if (-c.future_tolerance_s <= now - e["timestamp"] <= min(c.max_age_s, h["max_age_s"])
                    and abs(e["timestamp"] - request["received_monotonic"]) + e["timestamp_uncertainty_s"] <= c.max_time_delta_s):
                candidates.append(e)
        if not candidates:
            raise Unavailable("waiting_input", "no_time_matched_complete_cloud")
        chosen = min(candidates, key=lambda e: (abs(e["timestamp"] - request["received_monotonic"]), e["timestamp"]))
        payload = bounded_bytes(local_path(c.clouds, chosen["path"]), c.max_file_bytes)
        if hashlib.sha256(payload).hexdigest() != chosen.get("sha256"):
            raise Unavailable("waiting_input", "cloud_slot_overwritten_or_corrupt")
        metadata, xyz, intensity = cloud_payload(payload, c)
        for key in ("timestamp", "timestamp_uncertainty_s", "lidar_id", "serial", "frame_id", "clock_domain", "unit", "full_resolution"):
            if metadata.get(key) != chosen.get(key):
                raise ValueError("cloud_history_payload_mismatch:" + key)
        if len(xyz) != chosen.get("point_count"):
            raise ValueError("cloud_history_point_count_mismatch")
        identity = dict(metadata, generation=h["generation"], sequence=chosen["sequence"], sha256=chosen["sha256"],
                        boot_id=h["boot_id"])
        frame = SensorFrame(request, image, metadata, xyz, intensity, identity, "live",
                            dict(kind="existing_full_cloud_exchange", clock_pairing="host_receive_time",
                                 time_delta_s=abs(metadata["timestamp"] - request["received_monotonic"])))
        self.ensure_current(frame)
        if request.get('pipeline', {}).get('protocol') == SUCCESSOR_PROTOCOL:
            frame.provenance['pipeline'] = dict(request['pipeline'],
                acquire_started_monotonic=now, camera_read_monotonic=acquired_camera,
                acquired_monotonic=self.clock())
        return frame

    def claim(self, frame, control, worker_id, geometry):
        """Claim a fully acquired pair, or reject superseded unclaimed input."""
        pipeline = frame.request.get('pipeline', {})
        if pipeline.get('protocol') != SUCCESSOR_PROTOCOL:
            return None  # Legacy publishers keep their original handshake.
        if (not isinstance(pipeline.get('producer_id'), str) or not pipeline['producer_id'] or
                pipeline.get('worker_id') != worker_id or
                pipeline.get('selection') != control or
                not finite(pipeline.get('offered_monotonic')) or
                not finite(pipeline.get('published_monotonic')) or
                not frame.request['received_monotonic'] <= pipeline['offered_monotonic'] <= pipeline['published_monotonic'] <= self.clock()):
            raise Unavailable('needs_input', 'successor_producer_epoch_or_telemetry_invalid')
        with self.exchange.locked('cam1'):
            if self.exchange.peek('cam1') != frame.request:
                raise Unavailable('waiting_input', 'successor_superseded_before_claim')
            if validate_control(read_object(Path(self.config.runtime_dir)/'control.json')) != control:
                raise Unavailable('waiting_input', 'successor_selection_changed_before_claim')
            self.ensure_current(frame)
            geometry.authorize()
            publication = read_json(Path(self.config.runtime_dir)/'input-publication.json') or {}
            if (publication.get('protocol') != SUCCESSOR_PROTOCOL or
                    publication.get('producer_id') != pipeline['producer_id'] or
                    publication.get('request_id') != frame.request['request_id'] or
                    publication.get('image_sha256') != frame.request.get('image_sha256') or
                    not finite(publication.get('publish_committed_monotonic')) or
                    not pipeline['published_monotonic'] <= publication['publish_committed_monotonic'] <= self.clock()):
                raise Unavailable('needs_input', 'successor_publication_telemetry_mismatch')
            claim = dict(version=1, protocol=SUCCESSOR_PROTOCOL, state='active',
                claim_id=uuid.uuid4().hex, worker_id=worker_id,
                producer_id=pipeline['producer_id'], control=control,
                request=frame.request, cloud=frame.cloud_identity, geometry=geometry.provenance(),
                claimed_monotonic=self.clock())
            atomic_json(Path(self.config.runtime_dir)/'input-claim.json', claim, durable=False)
        frame.provenance['pipeline']['claim_id'] = claim['claim_id']
        frame.provenance['pipeline']['publish_committed_monotonic'] = publication['publish_committed_monotonic']
        frame.provenance['pipeline']['claimed_monotonic'] = claim['claimed_monotonic']
        return claim

    def recorded(self, relative):
        c = self.config
        if not c.recording_root:
            raise Unavailable("needs_input", "recording_root_not_configured")
        path = local_path(c.recording_root, relative)
        row = read_object(path)
        if row.get("version") != 1:
            raise ValueError("recorded_frame_version_invalid")
        request = row["request"]
        validate_request(request, max_pixels=c.max_pixels)  # Preserve original boot/time.
        if request["camera"] != "cam1":
            raise Unavailable("needs_input", "recorded_frame_requires_cam1")
        image_ref = row["image"]
        encoded = bounded_bytes(local_path(c.recording_root, image_ref["path"]), c.max_file_bytes)
        if hashlib.sha256(encoded).hexdigest() != image_ref["sha256"] or len(encoded) != image_ref["bytes"]:
            raise ValueError("recorded_image_hash_or_size_mismatch")
        image = decode_image(encoded, request, c)
        refs = [v for v in row["clouds"] if v.get("metadata", {}).get("lidar_id") == c.lidar_id]
        if len(refs) != 1:
            raise Unavailable("needs_input", "recorded_complete_cloud_missing_or_ambiguous")
        ref = refs[0]
        payload = bounded_bytes(local_path(c.recording_root, ref["path"]), c.max_file_bytes)
        digest = hashlib.sha256(payload).hexdigest()
        if digest != ref["sha256"]:
            raise ValueError("recorded_cloud_hash_mismatch")
        metadata, xyz, intensity = cloud_payload(payload, c)
        # field_record adds point_count and diagnostics to saved metadata.
        if any(ref["metadata"].get(k) != v for k, v in metadata.items()):
            raise ValueError("recorded_cloud_metadata_mismatch")
        if (metadata["clock_domain"] != request["clock_domain"]
                or abs(metadata["timestamp"] - request["received_monotonic"])
                + metadata.get("timestamp_uncertainty_s", 0) > c.max_time_delta_s):
            raise Unavailable("needs_input", "recorded_clock_or_pairing_unproven")
        identity = dict(metadata, generation=ref.get("history_generation"), sha256=digest)
        return SensorFrame(request, image, metadata, xyz, intensity, identity, "replay",
                           dict(kind="recorded_input", recording_frame=str(path), inference_executed=False,
                                capture_age_unknown_reason="recorded_clock_not_current_boot"))

    def ensure_current(self, frame):
        if frame.source != "live":
            return
        c, now = self.config, self.clock()
        try:
            validate_request(frame.request, now=now, max_age_s=c.max_age_s,
                             future_tolerance_s=c.future_tolerance_s, max_pixels=c.max_pixels)
        except ValueError as exc:
            if str(exc) == "Stale or future frame timestamp":
                raise Unavailable("waiting_input", "camera_stale_or_future_during_inference") from exc
            raise  # Malformed identity/geometry remains an input error.
        current = self.exchange.peek("cam1")
        if not current or any(current.get(k) != frame.request[k] for k in ("serial", "generation")):
            raise Unavailable("waiting_input", "camera_generation_changed")
        h = self._history(now)
        if h["generation"] != frame.cloud_identity["generation"]:
            raise Unavailable("waiting_input", "cloud_generation_changed")
        if not -c.future_tolerance_s <= now - frame.metadata["timestamp"] <= min(c.max_age_s, h["max_age_s"]):
            raise Unavailable("waiting_input", "cloud_expired_during_inference")
