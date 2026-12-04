"""Framing for sensor frames and model diagnostics over one SSH connection."""

import copy
from array import array
import json
import struct

import lz4.frame
import numpy as np
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import PointCloud2


POINTS, RGB, CAMERA_INFO, STATUS = 1, 2, 3, 4
MAGIC = b'P45E'
VERSION, PROTOCOL_MINOR = 2, 1
HEADER = struct.Struct('!4sBI')
LENGTH = struct.Struct('!I')
MAX_PAYLOAD = 16 * 1024 * 1024


def encode(channel, payload):
    if len(payload) > MAX_PAYLOAD:
        raise ValueError('Sensor frame exceeds the wire size limit')
    return HEADER.pack(MAGIC, channel, len(payload)) + payload


def frames(buffer):
    while len(buffer) >= HEADER.size:
        magic, channel, size = HEADER.unpack_from(buffer)
        if magic != MAGIC or size > MAX_PAYLOAD:
            raise ValueError('Unsupported or invalid P450 stream header')
        end = HEADER.size + size
        if len(buffer) < end:
            break
        payload = bytes(buffer[HEADER.size:end])
        del buffer[:end]
        if channel:
            yield channel, payload


def pack_cloud(cloud, detections):
    return LENGTH.pack(len(cloud)) + cloud + json.dumps(detections, allow_nan=False).encode()


def unpack_cloud(payload):
    if len(payload) < LENGTH.size:
        raise ValueError('Truncated cloud packet')
    (size,) = LENGTH.unpack_from(payload)
    start = LENGTH.size
    if start + size >= len(payload):
        raise ValueError('Truncated cloud packet or result')
    return payload[start:start + size], json.loads(payload[start + size:])


def pack_rgb(image, metadata):
    return pack_cloud(image, metadata)


def unpack_rgb(payload):
    # Legacy RGB packets contained CDR directly (ROS CDR encapsulation starts 00 01 00 00).
    if payload[:4] in (b'\x00\x01\x00\x00', b'\x00\x00\x00\x00'):
        try:
            return unpack_cloud(payload)
        except (ValueError, UnicodeDecodeError):
            return payload, {}
    return unpack_cloud(payload)


def compress_cloud(cloud):
    # Group values by byte position in each point before lossless compression.
    # Keep a raw layout for organized clouds that have row padding.
    packed_rows = cloud.point_step and cloud.row_step == cloud.width * cloud.point_step
    if packed_rows and cloud.data:
        wire_cloud = copy.copy(cloud)
        rows = np.frombuffer(cloud.data, dtype=np.uint8).reshape(-1, cloud.point_step)
        wire_cloud.data = array('B', rows.T.tobytes())
        return b'\x01' + lz4.frame.compress(serialize_message(wire_cloud))
    return b'\x00' + lz4.frame.compress(serialize_message(cloud))


def decompress_cloud(payload):
    flag, body = payload[:1], payload[1:]
    if flag not in (b'\x00', b'\x01'):
        raise ValueError('Unsupported cloud byte layout')
    cloud = deserialize_message(lz4.frame.decompress(body), PointCloud2)
    if flag == b'\x01':
        columns = np.frombuffer(cloud.data, dtype=np.uint8).reshape(cloud.point_step, -1)
        cloud.data = array('B', columns.T.tobytes())
    return cloud
