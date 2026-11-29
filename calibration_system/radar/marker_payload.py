"""Convert primary and candidate markers without a Qt or ROS dependency."""
import json
import math
import re


DETAIL_PATTERN = re.compile(
    r"r=(?P<range>-?[0-9.]+) m\s+az=(?P<az>-?[0-9.]+) deg.*"
    r"el=(?P<elevation>-?[0-9.]+) deg\s+RCS=(?P<rcs>-?[0-9.]+) dBsm\s+"
    r"PPV=(?P<ppv>-?[0-9.]+)%", re.DOTALL)


def marker_message_to_payload(message):
    active = [item for item in message.markers if item.action == item.ADD]
    primary = next((item for item in active if item.type == item.SPHERE
                    and item.ns == "corner_reflector"), None)
    candidates = next((item for item in active if item.type == item.SPHERE_LIST
                       and item.ns == "corner_reflector_candidates"), None)
    result = {"detected": False, "candidates": []}
    source = primary if primary is not None else candidates
    if source is None:
        return result
    result.update(frame_id=source.header.frame_id,
                  stamp_ns=source.header.stamp.sec * 1_000_000_000 + source.header.stamp.nanosec)
    if candidates is not None and candidates.header.frame_id == source.header.frame_id:
        result["candidates"] = [dict(x=p.x, y=p.y, z=p.z) for p in candidates.points[:800]
                                if all(math.isfinite(v) for v in (p.x, p.y, p.z))]
        try:
            meta = json.loads(candidates.text)
        except (ValueError, TypeError):
            meta = {}
        if isinstance(meta, dict):
            if meta.get("mode") in ("indoor", "outdoor"):
                result["mode"] = meta["mode"]
            for key in ("track_id", "wall_suppressed", "rear_suppressed"):
                if type(meta.get(key)) is int and meta[key] >= 0:
                    result[key] = meta[key]
    if primary is None:
        return result
    p = primary.pose.position
    x, y, z = p.x, p.y, p.z
    if not all(math.isfinite(v) for v in (x, y, z)):
        return result
    result.update(detected=True, x=x, y=y, z=z, range=math.sqrt(x*x + y*y + z*z),
                  azimuth=math.degrees(math.atan2(y, x)),
                  elevation=math.degrees(math.atan2(z, math.hypot(x, y))))
    label = next((item.text for item in active if item.type == item.TEXT_VIEW_FACING
                  and item.ns == primary.ns), "")
    match = DETAIL_PATTERN.search(label)
    if match:
        result.update({name: float(value) for name, value in match.groupdict().items()})
    return result
