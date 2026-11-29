"""Owned resources and relocatable, byte-preserving session copies."""
import json
import os
from functools import lru_cache
from pathlib import Path

RESOURCE_ROOT = Path(__file__).resolve().parent
PROJECT_ROOT = RESOURCE_ROOT.parents[1]
DATA_ROOT = Path(os.environ.get("AGPS_INTEGRATED_DATA_ROOT",
                               PROJECT_ROOT / "data/calibration_integrated")).resolve()


@lru_cache(maxsize=512)
def migration_for(directory):
    directory = Path(directory)
    for ancestor in (directory, *directory.parents):
        marker = ancestor / "migration.json"
        if marker.is_file():
            return ancestor, json.loads(marker.read_text())
        if ancestor == DATA_ROOT or ancestor == ancestor.parent:
            break
    return None


def relocate_document(path, data):
    """Translate paths in memory; archived files and their hashes stay intact."""
    migration = migration_for(str(Path(path).resolve().parent))
    if migration is None:
        return data
    root, info = migration
    rules = [(origin.rstrip("/"), str(root)) for origin in info["source_roots"]]
    for origin in info.get("driver_roots", []):
        rules.append((origin.rstrip("/"), str(RESOURCE_ROOT / "drivers/hesai_at128")))
    rules.sort(key=lambda item: len(item[0]), reverse=True)

    def move(value):
        if isinstance(value, str):
            for old, new in rules:
                if value == old or value.startswith(old + "/"):
                    return new + value[len(old):]
            return value
        if isinstance(value, list):
            return [move(item) for item in value]
        if isinstance(value, dict):
            return {key: move(item) for key, item in value.items()}
        return value
    return move(data)


def require_owned_session(path):
    path = Path(path).expanduser().resolve()
    if not path.is_relative_to(DATA_ROOT / "sessions"):
        raise ValueError("请导入会话副本：联合标定只写入 data/calibration_integrated/sessions")
    return path
