#!/usr/bin/env python3
"""Bridge a real ROS 2 PointCloud2 stream to bounded JSON Lines.

Nebula's ARS548 wrapper publishes the following PointCloud2 topics by default:

* ``/detection_points``: decoded ARS548 detections
* ``/object_points``: decoded ARS548 tracked objects

This process subscribes to one of those real topics and writes one compact
JSON object per received frame to stdout. It never creates fallback or
synthetic points. The default scalar field is ``intensity`` when available;
ARS548 detection clouds normally expose ``rcs`` instead, so ``rcs`` is used
as the scalar value and reported as ``intensity_field`` in the output.

Example:

    source /opt/ros/humble/setup.bash
    source drivers/ars548_nebula/install/setup.bash
    python3 -m calibration_system.radar.pointcloud_stream
    python3 -m calibration_system.radar.pointcloud_stream --topic /object_points

The module keeps its binary PointCloud2 decoder independent from rclpy where
possible, which makes malformed-message and size-limit behavior testable on a
machine without ROS 2 installed.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
import struct
import sys
from typing import Any, Iterable, Optional, Sequence, Tuple


try:
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
except ImportError:  # Keep pure decoding helpers importable without a ROS install.
    rclpy = None
    Node = object
    PointCloud2 = Any
    qos_profile_sensor_data = None

    class ExternalShutdownException(Exception):
        """Fallback type used only when rclpy is unavailable."""


DEFAULT_TOPIC = "/detection_points"
DEFAULT_MAX_POINTS = 256
DEFAULT_MAX_OUTPUT_BYTES = 262144
DEFAULT_INTENSITY_FIELDS = ("intensity", "rcs", "snr")


@dataclass(frozen=True)
class _FieldLayout:
    """Validated layout for one scalar PointCloud2 field."""

    name: str
    offset: int
    datatype: int
    count: int
    size: int
    format_code: str


# sensor_msgs/msg/PointField datatype constants.
_DATATYPE_LAYOUTS = {
    1: (1, "b"),   # INT8
    2: (1, "B"),   # UINT8
    3: (2, "h"),   # INT16
    4: (2, "H"),   # UINT16
    5: (4, "i"),   # INT32
    6: (4, "I"),   # UINT32
    7: (4, "f"),   # FLOAT32
    8: (8, "d"),   # FLOAT64
}


def _as_nonnegative_int(value: Any, name: str) -> int:
    try:
        result = int(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} is not an integer") from exc
    if result < 0:
        raise ValueError(f"{name} must not be negative")
    return result


def _field_layout(field: Any) -> _FieldLayout:
    name = str(getattr(field, "name", "") or "")
    offset = _as_nonnegative_int(getattr(field, "offset", 0), f"{name}.offset")
    datatype = _as_nonnegative_int(
        getattr(field, "datatype", 0), f"{name}.datatype")
    count = _as_nonnegative_int(getattr(field, "count", 1), f"{name}.count")
    if count <= 0:
        raise ValueError(f"PointCloud2 field {name!r} has an invalid count")
    layout = _DATATYPE_LAYOUTS.get(datatype)
    if layout is None:
        raise ValueError(
            f"PointCloud2 field {name!r} uses unsupported datatype {datatype}")
    size, format_code = layout
    return _FieldLayout(name, offset, datatype, count, size, format_code)


def _find_field(
    fields: Iterable[Any],
    names: Sequence[str],
) -> Optional[_FieldLayout]:
    candidates = {str(name).strip().lower() for name in names if str(name).strip()}
    for field in fields:
        layout = _field_layout(field)
        if layout.name.strip().lower() in candidates:
            return layout
    return None


def _header_stamp_ns(message: Any) -> int:
    header = getattr(message, "header", None)
    stamp = getattr(header, "stamp", None)
    if stamp is None:
        return 0
    try:
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    except (AttributeError, TypeError, ValueError):
        return 0


def _sample_indices(total_count: int, max_points: int) -> Tuple[int, ...]:
    """Return deterministic indices spread across the source cloud."""
    if total_count <= 0 or max_points <= 0:
        return ()
    if total_count <= max_points:
        return tuple(range(total_count))
    if max_points == 1:
        return (0,)
    last = total_count - 1
    return tuple((index * last) // (max_points - 1) for index in range(max_points))


def _read_scalar(
    data: memoryview,
    base_offset: int,
    field: _FieldLayout,
    endian_prefix: str,
) -> float:
    offset = base_offset + field.offset
    value_end = offset + field.size
    if offset < 0 or value_end > len(data):
        raise ValueError(
            f"PointCloud2 data is shorter than field {field.name!r} at offset {offset}")
    return struct.unpack_from(endian_prefix + field.format_code, data, offset)[0]


def _json_size(value: dict) -> int:
    # Include the newline written by emit_json_line in the configured bound.
    return len(json.dumps(value, ensure_ascii=False, separators=(",", ":")).encode("utf-8")) + 1


def _bounded_payload(payload: dict, max_output_bytes: int, sampled_count: int) -> dict:
    """Trim only emitted points until the JSON line fits the configured bound."""
    points = list(payload["points"])
    source_truncated = bool(payload.get("truncated", False))
    payload["truncated"] = source_truncated or len(points) < sampled_count
    payload["count"] = len(points)
    while _json_size(payload) > max_output_bytes and points:
        points.pop()
        payload["points"] = points
        payload["count"] = len(points)
        payload["truncated"] = True
    if _json_size(payload) > max_output_bytes:
        raise ValueError(
            "max-output-bytes is too small for the point cloud JSON envelope")
    return payload


def _bounded_error_payload(
    topic: Optional[str],
    error: str,
    message: str,
    max_output_bytes: int,
) -> dict:
    """Keep structured decode errors bounded just like successful frames."""
    payload = {
        "detected": False,
        "topic": str(topic or ""),
        "error": str(error),
        "message": str(message),
        "points": [],
    }
    while _json_size(payload) > max_output_bytes:
        text = payload.get("message", "")
        if text:
            if len(text) > 1:
                payload["message"] = text[: len(text) // 2]
            else:
                payload.pop("message", None)
            continue
        topic_text = payload.get("topic", "")
        if topic_text:
            if len(topic_text) > 1:
                payload["topic"] = topic_text[: len(topic_text) // 2]
            else:
                payload["topic"] = ""
            continue
        payload.pop("message", None)
        break
    return payload


def pointcloud_message_to_payload(
    message: Any,
    *,
    max_points: int = DEFAULT_MAX_POINTS,
    max_output_bytes: int = DEFAULT_MAX_OUTPUT_BYTES,
    intensity_fields: Sequence[str] = DEFAULT_INTENSITY_FIELDS,
    topic: Optional[str] = None,
) -> dict:
    """Decode a PointCloud2 message into one bounded JSON-compatible object.

    The decoder accepts all standard ROS PointField scalar datatypes, honors
    ``is_bigendian``, row padding, and multi-row clouds. Invalid xyz values
    are skipped rather than emitted as NaN or infinity.
    """
    if max_points <= 0:
        raise ValueError("max_points must be greater than zero")
    if max_output_bytes < 256:
        raise ValueError("max_output_bytes must be at least 256 bytes")

    width = _as_nonnegative_int(getattr(message, "width", 0), "width")
    height = _as_nonnegative_int(getattr(message, "height", 0), "height")
    total_count = width * height
    frame_id = str(getattr(getattr(message, "header", None), "frame_id", "") or "")
    payload = {
        "detected": False,
        "frame_id": frame_id,
        "stamp_ns": _header_stamp_ns(message),
        "topic": topic,
        "count": 0,
        "total_count": total_count,
        "sampled_count": 0,
        "invalid_count": 0,
        "truncated": total_count > max_points,
        "intensity_field": None,
        "points": [],
    }

    # A valid empty frame is normal when a decoder has no detections.
    if total_count == 0:
        return _bounded_payload(payload, max_output_bytes, 0)

    point_step = _as_nonnegative_int(getattr(message, "point_step", 0), "point_step")
    row_step = _as_nonnegative_int(getattr(message, "row_step", 0), "row_step")
    if point_step <= 0:
        raise ValueError("PointCloud2 point_step must be greater than zero")
    if row_step <= 0:
        row_step = point_step * width
    if row_step < point_step * width:
        raise ValueError("PointCloud2 row_step is smaller than one packed row")

    fields = tuple(getattr(message, "fields", ()) or ())
    x_field = _find_field(fields, ("x",))
    y_field = _find_field(fields, ("y",))
    z_field = _find_field(fields, ("z",))
    if x_field is None or y_field is None or z_field is None:
        raise ValueError("PointCloud2 must contain x, y, and z fields")
    scalar_field = _find_field(fields, intensity_fields)
    payload["intensity_field"] = scalar_field.name if scalar_field else None

    raw_data = getattr(message, "data", b"")
    try:
        data = memoryview(raw_data)
    except TypeError as exc:
        raise ValueError("PointCloud2 data is not a byte buffer") from exc
    if data.nbytes < (height - 1) * row_step + width * point_step:
        raise ValueError("PointCloud2 data is shorter than width/height/step describe")

    endian_prefix = ">" if bool(getattr(message, "is_bigendian", False)) else "<"
    indices = _sample_indices(total_count, max_points)
    points = []
    invalid_count = 0
    for flat_index in indices:
        row, column = divmod(flat_index, width)
        base_offset = row * row_step + column * point_step
        x = _read_scalar(data, base_offset, x_field, endian_prefix)
        y = _read_scalar(data, base_offset, y_field, endian_prefix)
        z = _read_scalar(data, base_offset, z_field, endian_prefix)
        if not all(math.isfinite(float(value)) for value in (x, y, z)):
            invalid_count += 1
            continue
        point = {
            "x": float(x),
            "y": float(y),
            "z": float(z),
            "intensity": None,
        }
        if scalar_field is not None:
            intensity = _read_scalar(data, base_offset, scalar_field, endian_prefix)
            point["intensity"] = (
                float(intensity) if math.isfinite(float(intensity)) else None)
        points.append(point)

    payload["points"] = points
    payload["count"] = len(points)
    payload["sampled_count"] = len(indices)
    payload["invalid_count"] = invalid_count
    payload["detected"] = bool(points)
    return _bounded_payload(payload, max_output_bytes, len(indices))


def emit_json_line(value: dict, stream: Any = None) -> bool:
    """Write one compact JSON object and turn a closed pipe into clean exit."""
    output = stream if stream is not None else sys.stdout
    try:
        output.write(json.dumps(value, ensure_ascii=False, separators=(",", ":")))
        output.write("\n")
        output.flush()
        return True
    except (BrokenPipeError, OSError):
        return False


if rclpy is not None:

    class PointCloudStream(Node):
        """ROS 2 subscriber that forwards real PointCloud2 frames as JSON."""

        def __init__(
            self,
            topic: str = DEFAULT_TOPIC,
            *,
            max_points: int = DEFAULT_MAX_POINTS,
            max_output_bytes: int = DEFAULT_MAX_OUTPUT_BYTES,
            intensity_fields: Sequence[str] = DEFAULT_INTENSITY_FIELDS,
        ):
            super().__init__("air_ground_perception_radar_pointcloud_stream")
            if not topic:
                raise ValueError("topic must not be empty")
            if max_points <= 0:
                raise ValueError("max_points must be greater than zero")
            if max_output_bytes < 256:
                raise ValueError("max_output_bytes must be at least 256 bytes")
            self.topic = topic
            self.max_points = max_points
            self.max_output_bytes = max_output_bytes
            self.intensity_fields = tuple(intensity_fields)
            self._pipe_closed = False
            self._subscription = self.create_subscription(
                PointCloud2,
                topic,
                self.callback,
                qos_profile_sensor_data,
            )

        def callback(self, message: Any) -> None:
            if self._pipe_closed:
                return
            try:
                payload = pointcloud_message_to_payload(
                    message,
                    max_points=self.max_points,
                    max_output_bytes=self.max_output_bytes,
                    intensity_fields=self.intensity_fields,
                    topic=self.topic,
                )
            except Exception as exc:
                payload = _bounded_error_payload(
                    self.topic,
                    "pointcloud_decode",
                    str(exc),
                    self.max_output_bytes,
                )
                self.get_logger().error(str(exc))
            self._pipe_closed = not emit_json_line(payload)
            if self._pipe_closed and rclpy.ok():
                rclpy.shutdown()


else:

    class PointCloudStream:
        """Import-time placeholder when ROS 2 Python is not installed."""

        def __init__(self, *args: Any, **kwargs: Any):
            raise RuntimeError("rclpy and sensor_msgs are required to run this stream")


def _positive_int(value: str) -> int:
    parsed = int(value)
    if parsed <= 0:
        raise argparse.ArgumentTypeError("value must be greater than zero")
    return parsed


def build_argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--topic",
        default=DEFAULT_TOPIC,
        help="real PointCloud2 topic; Nebula defaults to /detection_points",
    )
    parser.add_argument(
        "--max-points",
        type=_positive_int,
        default=DEFAULT_MAX_POINTS,
        help="maximum points emitted per JSON frame",
    )
    parser.add_argument(
        "--max-output-bytes",
        type=_positive_int,
        default=DEFAULT_MAX_OUTPUT_BYTES,
        help="maximum UTF-8 bytes emitted for one JSON frame",
    )
    parser.add_argument(
        "--intensity-field",
        dest="intensity_fields",
        action="append",
        default=None,
        help=(
            "scalar field preference; repeat to set order "
            "(default: intensity, then rcs, then snr)"
        ),
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_argument_parser()
    options, ros_args = parser.parse_known_args(argv)
    if options.max_output_bytes < 256:
        parser.error("--max-output-bytes must be at least 256")
    if rclpy is None:
        print(
            "ROS 2 Python is unavailable; source /opt/ros/humble/setup.bash "
            "before starting the point cloud stream.",
            file=sys.stderr,
        )
        return 2

    node = None
    try:
        rclpy.init(args=list(ros_args))
        node = PointCloudStream(
            options.topic,
            max_points=options.max_points,
            max_output_bytes=options.max_output_bytes,
            intensity_fields=(
                tuple(options.intensity_fields)
                if options.intensity_fields
                else DEFAULT_INTENSITY_FIELDS
            ),
        )
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except ExternalShutdownException:
        pass
    except Exception as exc:
        print(f"pointcloud_stream failed: {exc}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
