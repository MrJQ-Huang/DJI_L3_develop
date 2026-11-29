"""Small, explicit runtime-only pipeline selection; calibration stays separate."""
import json
import os
from pathlib import Path


DEFAULT_PROFILE = dict(version=1, transport="npy", direct_sources=False, max_inflight=10)


def validate_profile(value):
    if not isinstance(value, dict) or set(value) != set(DEFAULT_PROFILE):
        raise ValueError("Invalid perception pipeline profile fields")
    if type(value["version"]) is not int or value["version"] != 1:
        raise ValueError("Unsupported perception pipeline profile version")
    if value["transport"] not in ("npy", "memfd"):
        raise ValueError("Unsupported perception frame transport")
    if type(value["direct_sources"]) is not bool:
        raise ValueError("direct_sources must be boolean")
    if type(value["max_inflight"]) is not int or not 1 <= value["max_inflight"] <= 10:
        raise ValueError("max_inflight must be an integer from 1 to 10")
    return dict(value)


def read_profile(runtime_dir):
    explicit = os.environ.get("PERCEPTION_PIPELINE_PROFILE")
    path = Path(explicit).expanduser() if explicit else Path(runtime_dir) / "pipeline-profile.json"
    if not path.exists() and not explicit:
        return dict(DEFAULT_PROFILE)
    with path.open(encoding="utf-8") as source:
        return validate_profile(json.load(source))
