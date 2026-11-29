"""Full-resolution input adapters, with no ROS imports at module import time."""
from dataclasses import fields
import heapq
import io
import json
import os
from pathlib import Path
import sqlite3
import struct
import tempfile
from types import SimpleNamespace

import numpy as np

from .engine import CloudFrame


def cloud_bytes(cloud):
    """One complete atomic transport payload; the same schema as disk NPZ."""
    metadata = {f.name: getattr(cloud, f.name) for f in fields(cloud)
                if f.name not in ("xyz", "intensity", "intensity_convention")}
    metadata["version"] = 1
    arrays = dict(xyz=np.asarray(cloud.xyz))
    measured = getattr(cloud, "intensity", None)
    convention = getattr(cloud, "intensity_convention", None)
    if measured is not None and convention is None:
        convention = "raw_measured"  # CloudFrame's optional attribute is raw by contract.
    intensity = validate_intensity(measured, len(arrays["xyz"]), convention)
    if intensity is not None:
        arrays["intensity"] = intensity
        metadata["intensity_convention"] = "raw_measured"
    stream = io.BytesIO()
    np.savez(stream, **arrays, metadata=json.dumps(metadata, allow_nan=False))
    return stream.getvalue()


def validate_intensity(intensity, point_count, convention):
    """Validate the optional attribute without changing XYZ or removing NaNs."""
    if intensity is None:
        if convention is not None:
            raise ValueError("cloud_intensity_convention_without_array")
        return None
    intensity = np.asarray(intensity)
    if (intensity.ndim != 1 or len(intensity) != point_count
            or intensity.dtype.kind not in "fiu" or intensity.dtype.itemsize > 8
            or convention != "raw_measured"):
        raise ValueError("cloud_intensity_shape_dtype_or_convention_invalid")
    return intensity


def pointcloud2_xyz(message):
    """Decode every XYZ including organized rows/padding and either byte order.

    NaNs remain present until projection. Unsupported/malformed layouts fail
    instead of treating arbitrary bytes or a preview as a complete cloud.
    """
    width, height = int(message.width), int(message.height)
    step, row = int(message.point_step), int(message.row_step)
    if width < 0 or height < 0 or step < 1 or row < width * step or len(message.data) < row * height:
        raise ValueError("pointcloud2_layout_invalid")
    if len({f.name for f in message.fields}) != len(message.fields):
        raise ValueError("pointcloud2_duplicate_fields")
    mapping = {f.name: f for f in message.fields}
    endian = ">" if message.is_bigendian else "<"
    formats, offsets = [], []
    for name in ("x", "y", "z"):
        f = mapping.get(name)
        if f is None or f.count != 1 or f.datatype not in (7, 8):
            raise ValueError("pointcloud2_xyz_type_invalid")
        size = 4 if f.datatype == 7 else 8
        if f.offset < 0 or f.offset + size > step:
            raise ValueError("pointcloud2_offset_invalid")
        formats.append(endian + ("f4" if size == 4 else "f8"))
        offsets.append(f.offset)
    spans = [(off, off + np.dtype(fmt).itemsize) for off, fmt in zip(offsets, formats)]
    if any(max(a, c) < min(b, d) for i, (a, b) in enumerate(spans) for c, d in spans[i + 1:]):
        raise ValueError("pointcloud2_overlapping_fields")
    dtype = np.dtype({"names": ["x", "y", "z"], "formats": formats, "offsets": offsets, "itemsize": step})
    if not width or not height:
        return np.empty((0, 3), dtype=float)
    data = np.ndarray((height, width), dtype=dtype, buffer=bytes(message.data), strides=(row, step))
    return np.column_stack([data[n].reshape(-1) for n in ("x", "y", "z")]).astype(float, copy=False)


def pointcloud2_xyzi(message):
    """Decode XYZ unchanged plus optional measured intensity in the same order.

    Standard PointField INT8/UINT8/INT16/UINT16/INT32/UINT32/FLOAT32/FLOAT64
    are supported for intensity/reflection/reflectivity, with no normalization.
    Missing optional fields return None; malformed or ambiguous ones fail.
    The legacy XYZ-only decoder deliberately retains its original semantics.
    """
    # One immutable byte snapshot for both attributes, including row padding.
    message = SimpleNamespace(width=message.width, height=message.height, point_step=message.point_step,
                              row_step=message.row_step, is_bigendian=message.is_bigendian,
                              fields=message.fields, data=bytes(message.data))
    xyz = pointcloud2_xyz(message)
    candidates = [f for f in message.fields if f.name in ("intensity", "reflection", "reflectivity")]
    if not candidates:
        return xyz, None
    if len(candidates) != 1:
        raise ValueError("pointcloud2_intensity_ambiguous")
    selected = candidates[0]
    formats = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}
    if selected.count != 1 or selected.datatype not in formats:
        raise ValueError("pointcloud2_intensity_type_invalid")
    spans = []
    for field in message.fields:
        if (field.datatype not in formats or type(field.count) is not int or field.count < 1
                or type(field.offset) is not int or field.offset < 0):
            raise ValueError("pointcloud2_field_span_invalid")
        end = field.offset + np.dtype(formats[field.datatype]).itemsize * field.count
        if end > message.point_step:
            raise ValueError("pointcloud2_offset_invalid")
        spans.append((field, field.offset, end))
    start = selected.offset
    end = start + np.dtype(formats[selected.datatype]).itemsize
    if any(field is not selected and max(start, a) < min(end, b) for field, a, b in spans):
        raise ValueError("pointcloud2_overlapping_intensity_fields")
    endian = ">" if message.is_bigendian else "<"
    dtype = np.dtype(endian + formats[selected.datatype])
    if not message.width or not message.height:
        return xyz, np.empty(0, dtype=dtype.newbyteorder("="))
    values = np.ndarray((message.height, message.width), dtype=dtype, buffer=message.data,
                        offset=selected.offset, strides=(message.row_step, message.point_step))
    return xyz, values.reshape(-1).astype(dtype.newbyteorder("="), copy=True)


def save_cloud(path, cloud):
    """Atomically replace one NPZ containing full XYZ AND its identity/timing."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix=".cloud-", suffix=".npz", dir=path.parent)
    try:
        with os.fdopen(fd, "wb") as stream:
            stream.write(cloud_bytes(cloud))
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def load_cloud(path):
    with np.load(path, allow_pickle=False) as archive:
        metadata = json.loads(str(archive["metadata"].item()))
        if metadata.pop("version", None) != 1:
            raise ValueError("cloud_version_unsupported")
        xyz = np.asarray(archive["xyz"], float)
        if xyz.ndim != 2 or xyz.shape[1] != 3:
            raise ValueError("cloud_shape_invalid")
        if "intensity" in metadata:
            raise ValueError("cloud_intensity_must_be_separate_array")
        convention = metadata.pop("intensity_convention", None)
        intensity = archive["intensity"] if "intensity" in archive else None
        intensity = validate_intensity(intensity, len(xyz), convention)
        # Optional array extensions are not constructor arguments. This also
        # supports a legacy CloudFrame reference retained by an embedding caller;
        # unknown identity/timing metadata still fails at the strict constructor.
        cloud = CloudFrame(xyz=xyz, **metadata)
        cloud.intensity = intensity
        cloud.intensity_convention = convention
        return cloud


class _CDR:
    """Bounded CDR1 decoder for the fixed sensor_msgs/PointCloud2 schema."""
    def __init__(self, blob):
        self.data = memoryview(blob)
        if len(blob) < 4 or bytes(blob[:2]) not in (b"\0\0", b"\0\1"):
            raise ValueError("unsupported_cdr_encapsulation")
        self.endian = "<" if blob[1] else ">"
        self.offset = 4

    def take(self, size):
        if size < 0 or self.offset + size > len(self.data):
            raise ValueError("truncated_cdr")
        out = self.data[self.offset:self.offset + size]
        self.offset += size
        return out

    def number(self, fmt):
        size = struct.calcsize(fmt)
        self.take((-(self.offset - 4)) % size)
        return struct.unpack(self.endian + fmt, self.take(size))[0]

    def string(self):
        size = self.number("I")
        value = bytes(self.take(size))
        if not value or value[-1] != 0:
            raise ValueError("cdr_string_invalid")
        return value[:-1].decode("utf-8")


def decode_pointcloud2_cdr(blob):
    """Decode existing ROS2 sqlite rosbag messages without a ROS installation."""
    c = _CDR(blob)
    sec, nanosec, frame = c.number("i"), c.number("I"), c.string()
    if nanosec >= 1_000_000_000:
        raise ValueError("ros_stamp_invalid")
    height, width = c.number("I"), c.number("I")
    count = c.number("I")
    if count > 4096:
        raise ValueError("pointcloud2_field_count_invalid")
    point_fields = []
    for _ in range(count):
        point_fields.append(SimpleNamespace(name=c.string(), offset=c.number("I"),
                                            datatype=c.number("B"), count=c.number("I")))
    big = c.number("B")
    step, row = c.number("I"), c.number("I")
    data = bytes(c.take(c.number("I")))
    dense = c.number("B")
    if big not in (0, 1) or dense not in (0, 1):
        raise ValueError("pointcloud2_boolean_invalid")
    return SimpleNamespace(width=width, height=height, fields=point_fields,
                           is_bigendian=bool(big), point_step=step, row_step=row, data=data,
                           header=SimpleNamespace(frame_id=frame, stamp=SimpleNamespace(sec=sec, nanosec=nanosec)))


def read_rosbag(path, *, topic, lidar_id, serial, clock_domain, timestamp_source="header",
                up_vector=None, ground_plane=None):
    """Stream full clouds from real ROS2 .db3 bags in global record order.

    clock_domain MUST be explicitly supplied by the pairing manifest. Header
    stamps and record times are distinct; neither is called host_monotonic.
    Serial is a manifest/device binding: PointCloud2 itself contains no serial.
    """
    if not clock_domain or clock_domain == "host_monotonic" or timestamp_source not in ("header", "record"):
        raise ValueError("offline_clock_domain_or_source_invalid")
    path = Path(path).expanduser().resolve()
    databases = sorted(path.glob("*.db3")) if path.is_dir() else [path]
    if not databases or any(not p.is_file() or p.suffix != ".db3" for p in databases):
        raise ValueError("rosbag_sqlite_missing")

    def rows(database):
        connection = sqlite3.connect(database.as_uri() + "?mode=ro", uri=True)
        try:
            topics = connection.execute("SELECT id,name,type,serialization_format FROM topics WHERE name=?", (topic,)).fetchall()
            if not topics:
                return
            if len(topics) != 1 or topics[0][2:] != ("sensor_msgs/msg/PointCloud2", "cdr"):
                raise ValueError("rosbag_topic_type_invalid")
            for timestamp, blob in connection.execute("SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp,id", (topics[0][0],)):
                yield timestamp, blob
        finally:
            connection.close()

    streams = [rows(database) for database in databases]
    found = False
    try:
        for recorded_ns, blob in heapq.merge(*streams, key=lambda row: row[0]):
            found = True
            message = decode_pointcloud2_cdr(blob)
            stamp = message.header.stamp
            timestamp = (stamp.sec + stamp.nanosec * 1e-9) if timestamp_source == "header" else recorded_ns * 1e-9
            xyz, intensity = pointcloud2_xyzi(message)
            yield CloudFrame(xyz, lidar_id, serial, message.header.frame_id,
                             timestamp, clock_domain, full_resolution=True,
                             up_vector=up_vector, ground_plane=ground_plane, source="rosbag:" + str(path),
                             intensity=intensity, intensity_convention="raw_measured" if intensity is not None else None)
    finally:
        for stream in streams:
            stream.close()
    if not found:
        raise ValueError("rosbag_topic_empty_or_missing")
