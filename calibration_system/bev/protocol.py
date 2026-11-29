"""Small, bounded, versioned BEV filesystem protocol (stdlib only)."""
import json
import math
from pathlib import Path
import re

CLASSES = ["Pedestrian", "Cyclist", "Car"]
BOX_FORMAT = "x,y,z_bottom,dx,dy,dz,yaw"


class Unavailable(ValueError):
    def __init__(self, state, reason):
        self.state, self.reason = state, reason
        super().__init__(reason)


def bounded_bytes(path, limit):
    with Path(path).open("rb") as stream:
        data = stream.read(limit + 1)
    if len(data) > limit:
        raise ValueError("file_exceeds_byte_budget")
    return data


def read_object(path, limit=1024 * 1024):
    value = json.loads(bounded_bytes(path, limit))
    if not isinstance(value, dict):
        raise ValueError("expected_json_object")
    return value


def local_path(root, relative):
    if not isinstance(relative, str) or not relative or Path(relative).is_absolute():
        raise ValueError("expected_relative_path")
    root = Path(root).resolve()
    path = (root / relative).resolve()
    if not path.is_relative_to(root) or path == root:
        raise ValueError("path_outside_root")
    return path


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def validate_control(value):
    allowed = {"version", "enabled", "mode", "source", "fixture_id", "replay_kind", "recorded_frame", "revision"}
    if not isinstance(value, dict) or set(value) - allowed:
        raise ValueError("invalid_control_fields")
    if type(value.get("version")) is not int or value["version"] != 1:
        raise ValueError("unsupported_control_version")
    if type(value.get("enabled")) is not bool or value.get("mode") not in ("L", "CL"):
        raise ValueError("invalid_control_selection")
    value = dict(value)
    value.setdefault("source", "live")
    if value["source"] not in ("live", "replay"):
        raise ValueError("invalid_control_source")
    value.setdefault("replay_kind", "golden")
    if value["replay_kind"] not in ("golden", "recorded", "fixture_inference"):
        raise ValueError("invalid_replay_kind")
    value.setdefault("fixture_id", "00000")
    if not isinstance(value["fixture_id"], str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", value["fixture_id"]):
        raise ValueError("invalid_fixture_id")
    if "revision" in value and (type(value["revision"]) is not int or value["revision"] < 0):
        raise ValueError("invalid_control_revision")
    if value["source"] == "replay" and value["replay_kind"] == "recorded":
        if not isinstance(value.get("recorded_frame"), str) or not value["recorded_frame"]:
            raise ValueError("recorded_frame_required")
    return value


def validate_prediction(value):
    if not isinstance(value, dict) or value.get("classes") != CLASSES:
        raise ValueError("invalid_prediction_classes")
    if value.get("box_format") != BOX_FORMAT or value.get("coordinate_frame") != "model_reference":
        raise ValueError("invalid_prediction_coordinates")
    boxes, scores, labels = (value.get(k) for k in ("boxes", "scores", "labels"))
    if (not all(isinstance(v, list) for v in (boxes, scores, labels))
            or not len(boxes) == len(scores) == len(labels) or len(boxes) > 50):
        raise ValueError("invalid_prediction_lengths")
    for box, score, label in zip(boxes, scores, labels):
        if (not isinstance(box, list) or len(box) != 7 or not all(finite(v) for v in box)
                or any(v <= 0 for v in box[3:6]) or not finite(score) or not 0 <= score <= 1
                or type(label) is not int or not 0 <= label < len(CLASSES)):
            raise ValueError("invalid_prediction_box_score_or_label")
    json.dumps(value, allow_nan=False)
    return value
