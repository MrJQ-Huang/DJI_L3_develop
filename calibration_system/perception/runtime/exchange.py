"""Version 1 latest-frame exchange for a local POSIX filesystem.

Layout: ROOT/requests/camN.json, ROOT/results/camN.json,
ROOT/camN/{frame-<uuid>.npy,.lock}. image_path is relative to ROOT, so container
and host can mount the same exchange under different absolute paths.
The producer uses publish(image_bgr, camera=..., serial=..., generation=...,
frame_id=..., received_monotonic=...) -> request. The consumer uses
read_result(request) -> result | None; exact frame identity is mandatory.
publish adds optional image_sha256; the worker verifies it before image decode.
Default transport is lossless C-order uint8 BGR NPY, with PNG/JPEG read support.
When frame_format is omitted or None, ROOT/image-transport.json may select NPY
or memfd with exactly {"version":1,"transport":"npy"|"memfd"}; a missing file
selects NPY. An explicit frame_format always overrides this constructor-only
selection, including an invalid config. Reading config never starts a broker.
All headers/pixel budgets are checked before decoding or constructing a view;
EXIF orientation never rotates the raw camera pixels. frame_format="png" offers
lossless PNG compression level 0 for consumers that cannot yet read NPY.
frame_format="memfd" opts into sealed NPY FDs via a lazy local Unix broker;
requests explicitly carry image_transport="memfd" and a relative image_socket.
image_path is then a logical immutable NPY name, never an on-disk frame. Default
readers transparently mmap those requests. Producers must close() on shutdown;
releasing an exchange also attempts broker cleanup for legacy callers. Existing
consumer views remain valid after replacement and producer close.
External producers must use unique immutable image filenames, atomically write
the image before metadata, and own cleanup of their superseded image files.

The frame is written before requests/camN.json is atomically replaced. A short
per-camera flock protects reading the immutable file against producer cleanup.
No lock is held during inference. Only one current frame is retained; the worker holds at
most one decoded frame. Old results are rejected even across producer restarts.
Do not put the runtime directory on NFS or share it between different hosts.
"""
from contextlib import contextmanager
import fcntl
import hashlib
import io
import json
import math
import os
from pathlib import Path
import stat
import tempfile
import threading
import time
import uuid

from .image_header import NPY_MAGIC, encoded_image_dimensions, npy_frame_layout

CAMERAS = tuple(f"cam{i}" for i in range(1, 11))
IDENTITY_FIELDS = ("version", "request_id", "camera", "serial", "generation", "frame_id",
                   "received_monotonic", "width", "height")


def _configured_frame_format(root):
    """Read a small regular config; only an absent file uses the NPY default."""
    try:
        fd = os.open(root / "image-transport.json",
                     os.O_RDONLY | os.O_CLOEXEC | os.O_NOFOLLOW | os.O_NONBLOCK)
        try:
            if not stat.S_ISREG(os.fstat(fd).st_mode):
                raise ValueError("image-transport.json must be a regular file")
            encoded = os.read(fd, 4097)
        finally:
            os.close(fd)
    except FileNotFoundError:
        return "npy"
    except OSError as exc:
        raise ValueError("Cannot read image-transport.json") from exc

    def unique_fields(pairs):
        value = {}
        for key, item in pairs:
            if key in value:
                raise ValueError("Duplicate image-transport.json field")
            value[key] = item
        return value

    if len(encoded) > 4096:
        raise ValueError("image-transport.json exceeds size limit")
    try:
        value = json.loads(encoded, object_pairs_hook=unique_fields)
    except (ValueError, UnicodeError, RecursionError) as exc:
        raise ValueError("Invalid image-transport.json") from exc
    if (not isinstance(value, dict) or set(value) != {"version", "transport"}
            or type(value["version"]) is not int or value["version"] != 1
            or value["transport"] not in ("npy", "memfd")):
        raise ValueError("Invalid image-transport.json")
    return value["transport"]


def atomic_bytes(path, content, *, durable=True):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=path.parent)
    try:
        with os.fdopen(fd, "wb") as output:
            output.write(content)
            output.flush()
            if durable:
                os.fsync(output.fileno())
        os.replace(temporary, path)
    finally:
        try:
            os.unlink(temporary)
        except FileNotFoundError:
            pass


def atomic_json(path, value, *, durable=True):
    atomic_bytes(path, json.dumps(value, ensure_ascii=False, allow_nan=False,
                                 separators=(",", ":")).encode("utf-8"), durable=durable)


def read_json(path):
    try:
        path = Path(path)
        with path.open("rb") as source:
            encoded = source.read(8 * 1024 * 1024 + 1)
        if len(encoded) > 8 * 1024 * 1024:
            return None
        value = json.loads(encoded)
        return value if isinstance(value, dict) else None
    except (OSError, ValueError, UnicodeError):
        return None


def _finite(value):
    try:
        return type(value) in (float, int) and math.isfinite(value)
    except OverflowError:
        return False


def validate_detections(detections, width, height):
    """Reject malformed replacement backend output before it reaches consumers."""
    if not isinstance(detections, list):
        raise ValueError("detections must be a list")
    for detection in detections:
        if not isinstance(detection, dict):
            raise ValueError("detection must be an object")
        bbox = detection.get("bbox_xyxy")
        if (not isinstance(bbox, (list, tuple)) or len(bbox) != 4
                or not all(_finite(value) for value in bbox)
                or not 0 <= bbox[0] < bbox[2] <= width
                or not 0 <= bbox[1] < bbox[3] <= height):
            raise ValueError("Invalid original-image bbox_xyxy")
        if type(detection.get("class_id")) is not int or detection["class_id"] < 0:
            raise ValueError("Invalid class_id")
        if not isinstance(detection.get("label"), str) or not detection["label"]:
            raise ValueError("Invalid label")
        confidence = detection.get("confidence")
        if not _finite(confidence) or not 0 <= confidence <= 1:
            raise ValueError("Invalid confidence")
        for key in ("track_id", "distance_m", "distance_quality", "position_m", "lidar_id"):
            if key not in detection:
                raise ValueError(f"Missing detection field {key}")
        track_id = detection["track_id"]
        if track_id is not None and (type(track_id) is not int or track_id < 0):
            raise ValueError("Invalid track_id")
        distance = detection["distance_m"]
        if distance is not None and (not _finite(distance) or distance < 0):
            raise ValueError("Invalid distance_m")
        if not isinstance(detection["distance_quality"], dict):
            raise ValueError("Invalid distance_quality")
        position = detection["position_m"]
        if position is not None and (not isinstance(position, (list, tuple)) or len(position) != 3
                                     or not all(_finite(value) for value in position)):
            raise ValueError("Invalid position_m")
        if detection["lidar_id"] is not None and not isinstance(detection["lidar_id"], str):
            raise ValueError("Invalid lidar_id")
    # Also catches unserializable or nonfinite nested quality metadata.
    json.dumps(detections, allow_nan=False)
    return detections


def validate_request(request, *, now=None, max_age_s=5.0, future_tolerance_s=0.05,
                     max_pixels=40_000_000):
    if not isinstance(request, dict) or type(request.get("version")) is not int or request["version"] != 1:
        raise ValueError("Unsupported request version")
    if request.get("camera") not in CAMERAS or request.get("clock_domain") != "host_monotonic":
        raise ValueError("Invalid camera or clock_domain")
    for field in ("request_id", "serial", "generation", "frame_id", "image_path"):
        if not isinstance(request.get(field), str) or not request[field] or len(request[field]) > 4096:
            raise ValueError(f"Invalid {field}")
    for field in ("width", "height"):
        if type(request.get(field)) is not int or request[field] <= 0:
            raise ValueError(f"Invalid {field}")
    if request["width"] * request["height"] > max_pixels:
        raise ValueError("Frame exceeds max_pixels")
    digest = request.get("image_sha256")
    if digest is not None and (not isinstance(digest, str) or len(digest) != 64
                               or any(c not in "0123456789abcdef" for c in digest)):
        raise ValueError("Invalid image_sha256")
    if "image_transport" in request:
        if request["image_transport"] != "memfd":
            raise ValueError("Unsupported image_transport")
        from .memfd_frames import validate_metadata
        validate_metadata(request)
    timestamp = request.get("received_monotonic")
    if not _finite(timestamp) or timestamp < 0:
        raise ValueError("Invalid received_monotonic")
    if "captured_at" not in request or (request["captured_at"] is not None and
            (not _finite(request["captured_at"]) or request["captured_at"] < 0)):
        raise ValueError("Invalid captured_at")
    if now is not None and not -future_tolerance_s <= now - timestamp <= max_age_s:
        raise ValueError("Stale or future frame timestamp")
    return request


def result_matches(result, request, *, now=None, max_age_s=5.0, future_tolerance_s=0.05, max_pixels=40_000_000):
    try:
        validate_request(request, now=now, max_age_s=max_age_s,
                         future_tolerance_s=future_tolerance_s, max_pixels=max_pixels)
        if not isinstance(result, dict) or any(result.get(k) != request[k] for k in IDENTITY_FIELDS):
            return False
        if any(type(result.get(k)) is not int for k in ("version", "width", "height")):
            return False
        if not _finite(result.get("received_monotonic")):
            return False
        completed = result.get("completed_monotonic")
        inference_ms = result.get("inference_ms")
        if not _finite(completed) or completed < request["received_monotonic"]:
            return False
        if now is not None and completed > now + future_tolerance_s:
            return False
        if not _finite(inference_ms) or inference_ms < 0 or not isinstance(result.get("detections"), list):
            return False
        if "error" not in result or (result["error"] is not None and not isinstance(result["error"], str)):
            return False
        if "settings_revision" in result or "inference_config" in result:
            from .settings import FIELDS, validate_settings
            config = result.get("inference_config")
            if not isinstance(config, dict) or set(config) != set(FIELDS):
                return False
            validate_settings(dict(config, version=1, revision=result.get("settings_revision")),
                              allow_initial=True)
        validate_detections(result["detections"], request["width"], request["height"])
        if result["error"] is not None and result["detections"]:
            return False
        return True
    except (ValueError, KeyError, TypeError):
        return False


class LatestFrameExchange:
    def __init__(self, root, *, max_age_s=5.0, future_tolerance_s=0.05, max_pixels=40_000_000,
                 clock=None, frame_format=None):
        self.clock = clock
        if frame_format is not None and frame_format not in ("npy", "png", "memfd"):
            raise ValueError("frame_format must be npy, png or memfd")
        self.root = Path(root).expanduser().resolve()
        self.root.mkdir(parents=True, exist_ok=True)
        self.frame_format = _configured_frame_format(self.root) if frame_format is None else frame_format
        for name in ("requests", "results"):
            if (self.root / name).is_symlink():
                raise ValueError("Exchange directories must not be symlinks")
            (self.root / name).mkdir(exist_ok=True)
        if (not _finite(max_age_s) or max_age_s <= 0 or not _finite(future_tolerance_s)
                or future_tolerance_s < 0 or type(max_pixels) is not int or max_pixels < 1):
            raise ValueError("Invalid exchange limits")
        self.max_age_s = float(max_age_s)
        self.future_tolerance_s = float(future_tolerance_s)
        self.max_pixels = int(max_pixels)
        self._memfd_broker = None
        self._memfd_lock = threading.Lock()
        self._closed = False

    def close(self):
        """Stop this producer's broker and release its FDs, including after errors."""
        with self._memfd_lock:
            self._closed = True
            broker, self._memfd_broker = self._memfd_broker, None
            if broker is not None:
                broker.close()

    def __del__(self):
        """Best-effort cleanup for legacy owners that only release the exchange."""
        try:
            # __init__ can fail before the lock exists. No broker is created
            # until publish(), so such partial instances have nothing to close.
            if getattr(self, "_memfd_lock", None) is not None:
                self.close()
        except Exception:
            # Explicit close() still reports errors; finalization must not emit
            # unraisable exceptions, including during interpreter teardown.
            pass

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def _now(self):
        return time.monotonic() if self.clock is None else self.clock()

    def folder(self, camera):
        if camera not in CAMERAS:
            raise ValueError("Expected cam1..cam10")
        path = self.root / camera
        if path.is_symlink():
            raise ValueError("Camera directory must not be a symlink")
        path.mkdir(exist_ok=True)
        return path

    @contextmanager
    def locked(self, camera):
        with (self.folder(camera) / ".lock").open("a+b") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            try:
                yield self.folder(camera)
            finally:
                fcntl.flock(lock, fcntl.LOCK_UN)

    def validate(self, request, now=None):
        return validate_request(request, now=now, max_age_s=self.max_age_s,
                                future_tolerance_s=self.future_tolerance_s,
                                max_pixels=self.max_pixels)

    def peek(self, camera):
        return read_json(self.request_path(camera))

    def request_path(self, camera):
        if camera not in CAMERAS:
            raise ValueError("Expected cam1..cam10")
        return self.root / "requests" / f"{camera}.json"

    def result_path(self, camera):
        if camera not in CAMERAS:
            raise ValueError("Expected cam1..cam10")
        return self.root / "results" / f"{camera}.json"

    def publish(self, image_bgr, *, camera, serial, generation, frame_id,
                received_monotonic=None, captured_at=None, request_id=None):
        import cv2
        import numpy as np
        if (not isinstance(image_bgr, np.ndarray) or image_bgr.dtype != np.uint8
                or image_bgr.ndim != 3 or image_bgr.shape[2] != 3 or image_bgr.size == 0):
            raise ValueError("Expected nonempty HWC uint8 BGR frame")
        folder = self.folder(camera)
        extension = "npy" if self.frame_format == "memfd" else self.frame_format
        image_path = folder / f"frame-{uuid.uuid4().hex}.{extension}"
        request = dict(version=1, request_id=request_id or uuid.uuid4().hex, camera=camera,
                       serial=serial, generation=generation, frame_id=frame_id,
                       received_monotonic=self._now() if received_monotonic is None else received_monotonic,
                       captured_at=captured_at, clock_domain="host_monotonic",
                       image_path=image_path.relative_to(self.root).as_posix(),
                       width=int(image_bgr.shape[1]), height=int(image_bgr.shape[0]))
        self.validate(request, self._now())
        if self.frame_format == "memfd":
            return self._publish_memfd(image_bgr, request)
        if self.frame_format == "npy":
            stream = io.BytesIO()
            np.lib.format.write_array_header_1_0(stream, {
                "descr": "|u1", "fortran_order": False, "shape": image_bgr.shape})
            stream.write(memoryview(np.ascontiguousarray(image_bgr)).cast("B"))
            encoded_bytes = stream.getvalue()
        else:
            ok, encoded = cv2.imencode(".png", image_bgr, [cv2.IMWRITE_PNG_COMPRESSION, 0])
            if not ok:
                raise ValueError("Frame encoding failed")
            encoded_bytes = encoded.tobytes()
        request["image_sha256"] = hashlib.sha256(encoded_bytes).hexdigest()
        with self.locked(camera):
            self._validate_publication(request)
            # Latest-only IPC is ephemeral: atomic visibility is required, power
            # loss durability is not. Persistent offline outputs retain fsync.
            atomic_bytes(image_path, encoded_bytes, durable=False)
            try:
                atomic_json(self.request_path(camera), request, durable=False)
            except BaseException:
                image_path.unlink(missing_ok=True)
                raise
            # Invalidate the preceding result as part of the same publication lock.
            self.result_path(camera).unlink(missing_ok=True)
            for old_image in folder.glob("frame-*.*"):
                if old_image != image_path and old_image.suffix in (".png", ".npy"):
                    old_image.unlink(missing_ok=True)
        return request

    def _validate_publication(self, request):
        self.validate(request, self._now())
        old = self.peek(request["camera"])
        if old and old.get("request_id") == request["request_id"]:
            raise ValueError("request_id must be unique")
        if (old and _finite(old.get("received_monotonic"))
                and old["received_monotonic"] <= self._now() + self.future_tolerance_s
                and old["received_monotonic"] >= request["received_monotonic"]):
            raise ValueError("Frame timestamp must increase for each camera")

    def _publish_memfd(self, image, request):
        from .memfd_frames import FrameBroker, create_frame
        # Serialize lazy broker startup, publication and shutdown. Snapshot-only
        # exchanges never allocate a socket, thread or producer FD registry.
        with self._memfd_lock:
            if self._closed:
                raise ValueError("Exchange producer closed")
            fd, request["image_sha256"] = create_frame(image)
            try:
                camera = request["camera"]
                with self.locked(camera) as folder:
                    self._validate_publication(request)
                    if self._memfd_broker is None:
                        self._memfd_broker = FrameBroker(self.root)
                    request.update(image_transport="memfd", image_socket=self._memfd_broker.endpoint)
                    self.validate(request, self._now())
                    owned_fd, fd = fd, None
                    self._memfd_broker.publish(camera, request["image_path"], request["image_sha256"],
                        owned_fd, lambda: atomic_json(self.request_path(camera), request, durable=False))
                    self.result_path(camera).unlink(missing_ok=True)
                    for old_image in folder.glob("frame-*.*"):
                        if old_image.suffix in (".png", ".npy"):
                            old_image.unlink(missing_ok=True)
            finally:
                if fd is not None:
                    os.close(fd)
        return request

    def snapshot(self, camera, expected=None, *, now=None):
        """Read an atomic metadata/frame snapshot; return None if superseded."""
        import cv2
        import numpy as np
        with self.locked(camera) as folder:
            request = self.peek(camera)
            if request is None:
                return None
            self.validate(request, self._now() if now is None else now)
            if request["camera"] != camera:
                raise ValueError("Camera directory identity mismatch")
            if expected is not None and request != expected:
                return None
            if request.get("image_transport") == "memfd":
                from .memfd_frames import snapshot_frame
                return request, snapshot_frame(self.root, request, max_pixels=self.max_pixels)
            path = Path(request["image_path"])
            if not path.is_absolute():
                path = self.root / path
            if path.is_symlink() or not path.resolve().is_relative_to(self.root):
                raise ValueError("image_path must be a local camera frame inside runtime root")
            encoded_limit = self.max_pixels * 4 + 65536
            # Bound the read itself as well as the file's initial size: an
            # external producer could replace/grow it between stat and read.
            with path.open("rb") as source:
                if os.fstat(source.fileno()).st_size > encoded_limit:
                    raise ValueError("Encoded frame exceeds size limit")
                encoded = source.read(encoded_limit + 1)
            if len(encoded) > encoded_limit:
                raise ValueError("Encoded frame exceeds size limit")
            if request.get("image_sha256") is not None and hashlib.sha256(encoded).hexdigest() != request["image_sha256"]:
                raise ValueError("Frame content hash does not match request")
        # Header validation must precede imdecode: a tiny compressed file can
        # allocate a huge raster even when request metadata claims a small one.
        raw_npy = encoded.startswith(NPY_MAGIC)
        if raw_npy:
            width, height, offset = npy_frame_layout(encoded)
        else:
            width, height = encoded_image_dimensions(encoded)
        if width * height > self.max_pixels:
            raise ValueError("Encoded image dimensions exceed max_pixels")
        if (width, height) != (request["width"], request["height"]):
            raise ValueError("Encoded image dimensions do not match metadata")
        if raw_npy:
            # View on immutable bytes: removing/replacing the on-disk file cannot
            # change pixels currently used by inference. No second raster copy.
            frame = np.frombuffer(encoded, dtype=np.uint8, offset=offset).reshape(height, width, 3)
        else:
            frame = cv2.imdecode(np.frombuffer(encoded, dtype=np.uint8),
                                 cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
        if frame is None or frame.shape != (request["height"], request["width"], 3):
            raise ValueError("Decoded frame dimensions do not match metadata")
        return request, frame

    def write_result(self, request, result, *, now=None):
        with self.locked(request["camera"]) as folder:
            if self.peek(request["camera"]) != request:
                return False
            current_time = self._now() if now is None else now
            if not result_matches(result, request, now=current_time, max_age_s=self.max_age_s,
                                  future_tolerance_s=self.future_tolerance_s, max_pixels=self.max_pixels):
                return False
            atomic_json(self.result_path(request["camera"]), result, durable=False)
        return True

    def read_result(self, request, *, now=None, min_settings_revision=None):
        """Never overlay a result on a different request, generation or timestamp."""
        if min_settings_revision is not None and (type(min_settings_revision) is not int
                                                  or min_settings_revision < 0):
            raise ValueError("min_settings_revision must be a nonnegative integer")
        with self.locked(request["camera"]) as folder:
            if self.peek(request["camera"]) != request:
                return None
            result = read_json(self.result_path(request["camera"]))
            if min_settings_revision is not None:
                revision = result.get("settings_revision") if isinstance(result, dict) else None
                if type(revision) is not int or revision < min_settings_revision:
                    return None
            current_time = self._now() if now is None else now
            if result_matches(result, request, now=current_time, max_age_s=self.max_age_s,
                              future_tolerance_s=self.future_tolerance_s, max_pixels=self.max_pixels):
                return result
        return None
