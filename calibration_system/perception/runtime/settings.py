"""Global inference settings IPC; stdlib only, safe to import in the GUI.

``read_settings(root)`` reads persisted intent, not worker acknowledgment.
``write_settings(root, values, expected_revision=...) -> revision`` atomically
writes a complete, versioned document. values contains conf/iou/imgsz/classes.
Revision 0 denotes startup defaults; persisted revisions start at 1.
Only the worker thread applies settings, between frames, to its existing model.
"""
import copy
import fcntl
import json
import math
import os
from pathlib import Path

from .exchange import atomic_json

DEFAULT_CLASSES = (0, 1, 2, 3, 5, 7)
MAX_REVISION = 2**53 - 1
FIELDS = ("conf", "iou", "imgsz", "classes")


def validate_settings(value, *, allow_initial=False):
    if not isinstance(value, dict) or set(value) != {"version", "revision", *FIELDS}:
        raise ValueError("Settings require exactly version, revision, conf, iou, imgsz, classes")
    if type(value["version"]) is not int or value["version"] != 1:
        raise ValueError("Unsupported settings version")
    revision = value["revision"]
    if type(revision) is not int or not (0 if allow_initial else 1) <= revision <= MAX_REVISION:
        raise ValueError("Invalid settings revision")
    for key in ("conf", "iou"):
        number = value[key]
        if type(number) not in (int, float) or not 0 <= number <= 1 or not math.isfinite(number):
            raise ValueError(f"{key} must be finite and between 0 and 1")
    size = value["imgsz"]
    if type(size) is not int or not 32 <= size <= 2048 or size % 32:
        raise ValueError("imgsz must be a multiple of 32 between 32 and 2048")
    classes = value["classes"]
    if (not isinstance(classes, list) or any(type(c) is not int for c in classes)
            or classes not in ([0], list(DEFAULT_CLASSES))):
        raise ValueError("classes must be [0] or [0,1,2,3,5,7]")
    return copy.deepcopy(value)


def initial_settings(config):
    return validate_settings(dict(version=1, revision=0,
        conf=config.get("conf", .30), iou=config.get("iou", .70),
        imgsz=config.get("imgsz", 640), classes=config.get("classes", list(DEFAULT_CLASSES))),
        allow_initial=True)


def inference_config(settings):
    return {key: copy.deepcopy(settings[key]) for key in FIELDS}


def _unique_keys(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"Duplicate settings key: {key}")
        result[key] = value
    return result


def read_settings(runtime_dir):
    """Return validated intent, None only if absent, or raise ValueError."""
    path = Path(runtime_dir) / "settings.json"
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    except FileNotFoundError:
        return None
    except OSError as exc:
        raise ValueError(f"Cannot open settings: {exc}") from exc
    try:
        import stat
        with os.fdopen(fd, "rb") as source:
            if not stat.S_ISREG(os.fstat(source.fileno()).st_mode):
                raise ValueError("Settings must be a regular file")
            encoded = source.read(4097)
        if len(encoded) > 4096:
            raise ValueError("Settings exceed 4096 bytes")
        return validate_settings(json.loads(encoded, object_pairs_hook=_unique_keys))
    except (OSError, UnicodeError, ValueError, RecursionError) as exc:
        raise ValueError(f"Invalid settings: {exc}") from exc


def write_settings(runtime_dir, values, *, expected_revision=None):
    """Serialize writers; optional optimistic revision check prevents lost edits.

    Invalid existing files are not silently overwritten. Restore the last valid
    document before writing again if an external writer corrupts the file.
    """
    if not isinstance(values, dict) or set(values) != set(FIELDS):
        raise ValueError("values must contain exactly conf, iou, imgsz, classes")
    candidate = validate_settings(dict(values, version=1, revision=1))
    if expected_revision is not None and (type(expected_revision) is not int
            or not 0 <= expected_revision <= MAX_REVISION):
        raise ValueError("Invalid expected_revision")
    root = Path(runtime_dir)
    root.mkdir(parents=True, exist_ok=True)
    fd = os.open(root / ".settings.lock", os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    with os.fdopen(fd, "a+b") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        previous = read_settings(root)
        revision = previous["revision"] if previous else 0
        if expected_revision is not None and revision != expected_revision:
            raise ValueError(f"Settings revision conflict: expected {expected_revision}, found {revision}")
        candidate["revision"] = revision + 1
        validate_settings(candidate)
        atomic_json(root / "settings.json", candidate)
    return candidate["revision"]


class RuntimeSettings:
    """Worker-owned accepted state; rejected documents never replace it."""
    def __init__(self, root, config):
        self.root = Path(root)
        self._current = initial_settings(config)
        self.error = None

    def snapshot(self):
        return copy.deepcopy(self._current)

    def poll(self, apply):
        try:
            candidate = read_settings(self.root)
            if candidate is None:
                if self._current["revision"]:
                    raise ValueError("Settings disappeared; retaining last accepted revision")
            elif candidate["revision"] < self._current["revision"]:
                raise ValueError("Settings revision moved backwards")
            elif candidate["revision"] == self._current["revision"]:
                if candidate != self._current:
                    raise ValueError("Settings changed without a new revision")
            else:
                apply(copy.deepcopy(candidate))
                self._current = candidate
            self.error = None
        except (ValueError, OSError, TypeError) as exc:
            self.error = str(exc)[:2000]
        return self.snapshot()
