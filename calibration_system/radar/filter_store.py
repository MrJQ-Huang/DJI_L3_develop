"""Persist confirmed detector filters as a local ROS parameter overlay."""
import os
from pathlib import Path
import tempfile

import yaml

from .filter_parameters import validate_filter_parameters


def filter_settings_path(workspace=None):
    if workspace is None:
        workspace = Path(__file__).resolve().parents[2] / "drivers" / "ars548_nebula"
    return Path(workspace).expanduser().resolve() / "config" / "corner_reflector.local.yaml"


def save_filter_parameters(path, values):
    values = validate_filter_parameters(values)
    path = Path(path)
    payload = {"corner_reflector_detector": {"ros__parameters": values}}
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        # A failed write must leave the last working startup configuration intact.
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent,
                                         prefix=f".{path.name}.", suffix=".tmp",
                                         delete=False) as stream:
            temporary = Path(stream.name)
            yaml.safe_dump(payload, stream, sort_keys=False)
            stream.flush()
            os.fchmod(stream.fileno(), 0o644)
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
