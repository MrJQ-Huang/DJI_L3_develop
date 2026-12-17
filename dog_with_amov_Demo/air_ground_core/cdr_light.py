"""CDR1 readers for the three ROS messages carried in P45E."""

from __future__ import annotations

from dataclasses import dataclass
import struct

import numpy as np


MAX_DATA = 64 * 1024 * 1024


@dataclass(frozen=True)
class Header:
    stamp_ns: int
    frame_id: str


@dataclass(frozen=True)
class PointField:
    name: str
    offset: int
    datatype: int
    count: int


@dataclass(frozen=True)
class PointCloud2:
    header: Header
    height: int
    width: int
    fields: tuple
    point_step: int
    row_step: int
    is_bigendian: bool
    is_dense: bool
    data: bytes

    def xyzi(self):
        names = {field.name: field for field in self.fields}
        columns = ('x', 'y', 'z', 'intensity')
        order = '>' if self.is_bigendian else '<'
        if any(name not in names or names[name].datatype != 7 or names[name].count != 1
               or names[name].offset + 4 > self.point_step for name in columns):
            raise ValueError('P45E expected FLOAT32 XYZI')
        dtype = np.dtype({'names': columns, 'formats': [order + 'f4'] * 4,
                          'offsets': [names[key].offset for key in columns], 'itemsize': self.point_step})
        view = np.ndarray((self.height, self.width), dtype=dtype,
                          strides=(self.row_step, self.point_step), buffer=self.data)
        result = np.column_stack([view[key].ravel() for key in columns]).astype(np.float32, copy=False)
        result.setflags(write=False)
        return result


@dataclass(frozen=True)
class CompressedImage:
    header: Header
    format: str
    data: bytes


@dataclass(frozen=True)
class CameraInfo:
    header: Header
    height: int
    width: int
    distortion_model: str
    d: tuple
    k: tuple
    r: tuple
    p: tuple
    binning_x: int
    binning_y: int
    roi: tuple


class Reader:
    def __init__(self, wire):
        prefix = bytes(wire[:4])
        if len(prefix) != 4 or prefix[:2] not in (b'\0\0', b'\0\1'):
            raise ValueError('Expected ROS 2 CDR1')
        self.order = '<' if prefix[1] else '>'
        self.wire = memoryview(wire)[4:]
        self.cursor = 0

    def take(self, count):
        end = self.cursor + count
        if not 0 <= count <= MAX_DATA or end > len(self.wire):
            raise ValueError('Truncated or oversized CDR value')
        value = self.wire[self.cursor:end]
        self.cursor = end
        return value

    def values(self, kind, width, count=1):
        if not count:
            return ()
        self.take(-self.cursor % width)
        return struct.unpack(self.order + str(count) + kind, self.take(width * count))

    def uint(self):
        return self.values('I', 4)[0]

    def boolean(self):
        value = self.take(1)[0]
        if value > 1:
            raise ValueError('Invalid CDR boolean')
        return bool(value)

    def blob(self):
        return self.take(self.uint()).tobytes()

    def string(self):
        value = self.blob()
        if not value or value[-1] != 0:
            raise ValueError('Invalid CDR string')
        return value[:-1].decode()

    def header(self):
        sec = self.values('i', 4)[0]
        ns = self.uint()
        if ns >= 1_000_000_000:
            raise ValueError('Invalid ROS stamp')
        return Header(sec * 1_000_000_000 + ns, self.string())


def deserialize_pointcloud2(cdr, layout=0):
    reader = Reader(cdr)
    header = reader.header()
    height, width, count = (reader.uint() for _ in range(3))
    if height > 1_000_000 or width > 1_000_000 or count > 128:
        raise ValueError('Invalid point cloud geometry')
    fields = tuple(PointField(reader.string(), reader.uint(), reader.take(1)[0], reader.uint())
                   for _ in range(count))
    big = reader.boolean()
    point_step, row_step = reader.uint(), reader.uint()
    data = reader.blob()
    dense = reader.boolean()
    if not point_step or row_step < point_step * width or height * row_step != len(data):
        raise ValueError('PointCloud2 size and strides disagree')
    if layout == 1:
        if row_step != point_step * width:
            raise ValueError('Transposed cloud cannot contain row padding')
        data = np.frombuffer(data, dtype=np.uint8).reshape(point_step, -1).T.tobytes()
    elif layout != 0:
        raise ValueError('Unknown point cloud layout')
    return PointCloud2(header, height, width, fields, point_step, row_step, big, dense, data)


def decode_cloud(wire):
    try:
        from lz4.frame import LZ4FrameDecompressor
    except ImportError as error:
        raise RuntimeError('P45E 点云解码需要 python3-lz4') from error
    if not wire or wire[0] not in (0, 1):
        raise ValueError('Invalid compressed cloud layout')
    decoder = LZ4FrameDecompressor()
    cdr = decoder.decompress(wire[1:], max_length=MAX_DATA + 1)
    if len(cdr) > MAX_DATA or not decoder.eof or decoder.unused_data:
        raise ValueError('Invalid or oversized LZ4 Frame')
    return deserialize_pointcloud2(cdr, wire[0])


def deserialize_compressed_image(cdr):
    reader = Reader(cdr)
    return CompressedImage(reader.header(), reader.string(), reader.blob())


def deserialize_camera_info(cdr):
    reader = Reader(cdr)
    header = reader.header()
    height, width = reader.uint(), reader.uint()
    model, count = reader.string(), reader.uint()
    if not (0 < width <= 8192 and 0 < height <= 8192) or count > 64:
        raise ValueError('Invalid CameraInfo dimensions')
    d, k, r, p = (reader.values('d', 8, size) for size in (count, 9, 9, 12))
    a, b = reader.uint(), reader.uint()
    roi = (*reader.values('I', 4, 4), reader.boolean())
    return CameraInfo(header, height, width, model, d, k, r, p, a, b, roi)
