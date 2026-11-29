"""Physical camera positions, independent of enumeration order and IP address."""
import json
from pathlib import Path

CAMERA_SUFFIXES = ("9859", "9878", "9853", "9768", "9776",
                   "9873", "9874", "9817", "9782", "6060")
BOUND_CAMERA_COUNT = len(CAMERA_SUFFIXES)
UNBOUND_CAMERA_COUNT = 5
SERIAL_CACHE = Path(__file__).with_name("camera_serials.json")
# Only full serials already verified on this workstation belong in this seed.
VERIFIED_SERIALS = ("DB2189859", "DB2189878", "DB2189853", "DB2189768",
                    "DB2189776", "DB2189873", "DB2189874", "DB2189817",
                    "DB2189782", "DB1416060")


def resolve_positions(devices, known=None, require_all=False):
    positions = dict(known or {})
    for index, suffix in enumerate(CAMERA_SUFFIXES, 1):
        matches = {entry["serial"] for entry in devices
                   if str(entry.get("model", "")).startswith("MV-CS023-") and
                   str(entry.get("serial", "")).endswith(suffix)}
        if len(matches) > 1:
            raise ValueError(f"cam{index} 尾号 {suffix} 对应多个完整序列号，禁止自动绑定")
        if not matches:
            if require_all:
                raise ValueError(f"cam{index} 尾号 {suffix} 未枚举到，未修改任何相机IP")
            continue
        serial = next(iter(matches))
        previous = {s for s, p in positions.items() if p == f"cam{index}"}
        if previous and previous != {serial}:
            raise ValueError(f"cam{index} 完整序列号与已绑定设备不一致")
        positions[serial] = f"cam{index}"
    return positions


def position_number(serial, positions):
    return int(positions[serial][3:]) if serial in positions else BOUND_CAMERA_COUNT + 1


CAMERA_POSITIONS = {serial: f"cam{CAMERA_SUFFIXES.index(serial[-4:]) + 1}"
                    for serial in VERIFIED_SERIALS}
if SERIAL_CACHE.is_file():
    saved = json.loads(SERIAL_CACHE.read_text(encoding="utf-8"))
    CAMERA_POSITIONS.update(resolve_positions(saved, CAMERA_POSITIONS, require_all=True))
