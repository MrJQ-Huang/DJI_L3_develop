"""Pure-Python X30E binary framing and transposed-LZ4 point cloud codec (Python 3.8+)."""

import json
import re
import struct
import lz4.frame
import numpy as np

SAFE_RECORD_TAG_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,39}$")

MAGIC = b"X30E"
CH_HEARTBEAT = 0
CH_CLOUD = 1
CH_JOINT = 2
CH_STATUS = 4

HEADER_STRUCT = struct.Struct("!4sBI")
LEN_STRUCT = struct.Struct("!I")
MAX_FRAME_BYTES = 32 * 1024 * 1024
MAX_POINTS = 300_000

LAYOUT_RAW_XYZI = 0
LAYOUT_TRANSPOSED_XYZI = 1


def encode_packet(channel: int, payload: bytes) -> bytes:
    if len(payload) > MAX_FRAME_BYTES:
        raise ValueError(f"Payload too large: {len(payload)} bytes")
    return HEADER_STRUCT.pack(MAGIC, channel, len(payload)) + payload


def iter_packets(buffer: bytearray):
    """Yield (channel, payload_bytes) from a mutable bytearray buffer."""
    while len(buffer) >= HEADER_STRUCT.size:
        magic, channel, size = HEADER_STRUCT.unpack_from(buffer)
        if magic != MAGIC or size > MAX_FRAME_BYTES:
            raise ValueError(f"Invalid X30E packet header: magic={magic!r}, size={size}")
        end = HEADER_STRUCT.size + size
        if len(buffer) < end:
            break
        payload = bytes(buffer[HEADER_STRUCT.size : end])
        del buffer[:end]
        if channel != CH_HEARTBEAT:
            yield channel, payload


def compress_xyzi(points_xyzi: np.ndarray, transpose: bool = True) -> bytes:
    """Compress an (N, 4) float32 little-endian XYZI array with optional byte transposition."""
    arr = np.ascontiguousarray(points_xyzi, dtype="<f4")
    if arr.ndim != 2 or arr.shape[1] != 4:
        raise ValueError(f"Expected (N, 4) float32 array, got {arr.shape}")
    n_pts = arr.shape[0]
    if n_pts == 0:
        return bytes([LAYOUT_RAW_XYZI]) + lz4.frame.compress(b"")
    if transpose:
        raw_u8 = arr.view(np.uint8).reshape(n_pts, 16)
        transposed = np.ascontiguousarray(raw_u8.T)
        return bytes([LAYOUT_TRANSPOSED_XYZI]) + lz4.frame.compress(transposed.tobytes())
    return bytes([LAYOUT_RAW_XYZI]) + lz4.frame.compress(arr.tobytes())


def decompress_xyzi(blob: bytes) -> np.ndarray:
    """Decompress bytes produced by compress_xyzi back into an (N, 4) float32 array."""
    if not blob:
        raise ValueError("Empty compressed cloud blob")
    layout = blob[0]
    raw = lz4.frame.decompress(blob[1:])
    if len(raw) == 0:
        return np.empty((0, 4), dtype=np.float32)
    if len(raw) % 16 != 0:
        raise ValueError(f"Decompressed byte size {len(raw)} is not a multiple of 16")
    n_pts = len(raw) // 16
    if n_pts > MAX_POINTS:
        raise ValueError(f"Point count {n_pts} exceeds MAX_POINTS={MAX_POINTS}")
    if layout == LAYOUT_TRANSPOSED_XYZI:
        cols = np.frombuffer(raw, dtype=np.uint8).reshape(16, n_pts)
        xyzi_bytes = np.ascontiguousarray(cols.T)
        return xyzi_bytes.view("<f4").reshape(n_pts, 4).astype(np.float32, copy=False)
    if layout == LAYOUT_RAW_XYZI:
        return np.frombuffer(raw, dtype="<f4").reshape(n_pts, 4).astype(np.float32, copy=True)
    raise ValueError(f"Unsupported cloud layout flag: {layout}")


def pack_cloud_frame(points_xyzi: np.ndarray, metadata: dict) -> bytes:
    comp = compress_xyzi(points_xyzi, transpose=True)
    meta_bytes = json.dumps(metadata, separators=(",", ":"), allow_nan=False).encode("utf-8")
    payload = LEN_STRUCT.pack(len(comp)) + comp + meta_bytes
    return encode_packet(CH_CLOUD, payload)


def unpack_cloud_frame(payload: bytes):
    if len(payload) < LEN_STRUCT.size:
        raise ValueError("Truncated cloud frame payload")
    (comp_len,) = LEN_STRUCT.unpack_from(payload)
    start = LEN_STRUCT.size
    end = start + comp_len
    if end > len(payload):
        raise ValueError("Truncated compressed cloud body")
    points = decompress_xyzi(payload[start:end])
    metadata = json.loads(payload[end:].decode("utf-8"))
    return points, metadata


def pack_joint_frame(dog_xyzi: np.ndarray, uav_xyzi: np.ndarray, metadata: dict) -> bytes:
    """Pack synchronized (dog_xyzi, uav_xyzi, metadata) in unified world_dog frame."""
    dog_comp = compress_xyzi(dog_xyzi, transpose=True)
    uav_comp = compress_xyzi(uav_xyzi, transpose=True)
    meta_bytes = json.dumps(metadata, separators=(",", ":"), allow_nan=False).encode("utf-8")
    payload = (
        LEN_STRUCT.pack(len(dog_comp)) + dog_comp + LEN_STRUCT.pack(len(uav_comp)) + uav_comp + meta_bytes
    )
    return encode_packet(CH_JOINT, payload)


def unpack_joint_frame(payload: bytes):
    """Unpack (dog_xyzi, uav_xyzi, metadata) from a CH_JOINT packet."""
    if len(payload) < 2 * LEN_STRUCT.size:
        raise ValueError("Truncated joint frame payload")
    (dog_len,) = LEN_STRUCT.unpack_from(payload, 0)
    p1 = LEN_STRUCT.size
    p2 = p1 + dog_len
    if p2 + LEN_STRUCT.size > len(payload):
        raise ValueError("Truncated dog cloud in joint frame")
    (uav_len,) = LEN_STRUCT.unpack_from(payload, p2)
    p3 = p2 + LEN_STRUCT.size
    p4 = p3 + uav_len
    if p4 > len(payload):
        raise ValueError("Truncated uav cloud in joint frame")
    dog_pts = decompress_xyzi(payload[p1:p2])
    uav_pts = decompress_xyzi(payload[p3:p4])
    metadata = json.loads(payload[p4:].decode("utf-8"))
    return dog_pts, uav_pts, metadata


def pack_status(status_dict: dict) -> bytes:
    raw = json.dumps(status_dict, separators=(",", ":"), allow_nan=False).encode("utf-8")
    return encode_packet(CH_STATUS, raw)


def unpack_status(payload: bytes) -> dict:
    return json.loads(payload.decode("utf-8"))


def validate_control(obj):
    """Shared command contract for demo, WebSocket and X30 stdin."""
    models = ("pointpillars", "centerpoint")
    fields = {
        "set_dog_config": dict(
            enabled=bool,
            model=models,
            grid=("256", "320"),
            conf=(0, 1),
            detect_hz=(0.5, 10),
            record_enabled=bool,
        ),
        "set_uav_config": dict(link_enabled=bool, enabled=bool, lidar_backend=models, lidar_conf=(0.1, 0.8)),
        "set_stream_budget": dict(dog_max_points=(0, 50000), uav_max_points=(0, 50000), stream_hz=(2, 20)),
        "coarse": dict(x=(-100, 100), y=(-100, 100), yaw_deg=(-360, 360), force=bool),
        "set_anchor_lock": dict(frozen=bool),
        "set_shared_map": dict(enabled=bool),
        "set_dataset_record": dict(active=bool, tag="record_tag", save_images=bool),
        "clear_shared_map": {},
        "clear_trails": {},
        "reconnect_uav": {},
        "realign": {},
    }
    if not isinstance(obj, dict) or not isinstance(obj.get("cmd"), str) or obj["cmd"] not in fields:
        raise ValueError("未知控制指令")
    cmd = obj["cmd"]
    result = {"cmd": cmd}
    for key, value in obj.items():
        if key == "cmd":
            continue
        rule = fields[cmd].get(key)
        if key == "grid":
            value = str(value)
        if rule is bool:
            valid = type(value) is bool
        elif rule == "record_tag":
            valid = isinstance(value, str) and (value == "" or bool(SAFE_RECORD_TAG_RE.fullmatch(value)))
        elif not rule:
            valid = False
        elif isinstance(rule[0], str):
            valid = value in rule
        else:
            valid = type(value) in (int, float) and rule[0] <= value <= rule[1]
            if key.endswith("_points"):
                valid = valid and type(value) is int
        if not valid:
            raise ValueError("无效配置 " + key)
        result[key] = value
    return result
