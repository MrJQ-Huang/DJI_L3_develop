"""Read-only presentation cache; never used to authorize a calibration job.

Check metadata on every page entry/explicit refresh, rather than using a TTL or
only dataset revisions (files can also be edited by tools outside the GUI).
Walking directory entries does not read image, cloud or rosbag payloads.
"""
import json
import os
import stat


def tree_signature(root):
    result = []

    def visit(path):
        try:
            info = os.lstat(path)
        except FileNotFoundError:
            result.append((str(path), None))
            return
        result.append((str(path), info.st_dev, info.st_ino, info.st_mode,
                       info.st_size, info.st_mtime_ns, info.st_ctime_ns))
        if stat.S_ISDIR(info.st_mode):
            with os.scandir(path) as entries:
                children = sorted(entry.path for entry in entries)
            for child in children:
                visit(child)
        elif stat.S_ISLNK(info.st_mode):
            # Do not recurse through links. Their target metadata still makes a
            # replaced/modified target invalidate any previously displayed QA.
            try:
                target = os.stat(path)
                result.append((str(path), "target", target.st_ino, target.st_size,
                               target.st_mtime_ns, target.st_ctime_ns))
            except FileNotFoundError:
                result.append((str(path), "target", None))

    visit(root)
    return tuple(result)


class DisplayCache:
    def __init__(self):
        self._signature = None
        self._values = {}

    def check(self, session):
        # Include in-memory imports/profile changes as well as on-disk files.
        # A whole-session inventory also covers archived reports, raw manifests,
        # selections, ROI/proposals, recycle/diagnostics and all QA dependencies.
        from ..paths import RESOURCE_ROOT
        signature = (str(session.root), json.dumps(session.data, sort_keys=True),
                     tree_signature(session.root),
                     tree_signature(RESOURCE_ROOT / "lidar/board_detection.py"))
        if signature != self._signature:
            self._signature = signature
            self._values.clear()
            return True
        return False

    def get(self, key, build):
        if key not in self._values:
            self._values[key] = build()
        return self._values[key]

    def clear(self):
        self._signature = None
        self._values.clear()
