"""Shared, workstation-verified LiDAR defaults and read-only PTC identity."""
import ipaddress
import json
from pathlib import Path
import re
import subprocess

from calibration_system.integrated_calibration.tools.at128_ptp import query

DRIVER_ROOT = Path(__file__).resolve().parents[1] / "drivers/hesai_at128"
_QT = DRIVER_ROOT / "config/qt128"
_DEVICES = {
    "AT128": dict(device_ip="192.168.1.202", host_ip="192.168.1.88", port=2369,
        source_port=10000, serial="AT37CB509C33CD54",
        correction=str(DRIVER_ROOT / "SDK/correction/angle_correction/AT128P_192.168.1.202_Angle_Correction.dat"),
        firetimes=""),
    "QT128": dict(device_ip="192.168.1.201", host_ip="0.0.0.0", port=2368,
        source_port=10000, serial="QT39CF549239CE51",
        correction=str(_QT / "QT39CF549239CE51_angle.csv"),
        firetimes=str(_QT / "QT39CF549239CE51_firetime.csv")),
}


def device_defaults(model):
    return dict(_DEVICES[model])


def source_interface(address):
    if not address or address == "0.0.0.0":
        return None
    result = subprocess.run(["ip", "-j", "-4", "addr", "show"], check=True,
                            capture_output=True, text=True, timeout=2)
    matches = [item["ifname"] for item in json.loads(result.stdout)
               if any(a.get("local") == address for a in item.get("addr_info", []))]
    if len(matches) != 1:
        raise ValueError("所选主机IP未唯一对应本机网口")
    return matches[0]


def decode_serial(payload, model):
    # PTC inventory's first field is an 18-byte, NUL-padded ASCII serial.
    if len(payload) < 18:
        raise ValueError("雷达设备信息响应不完整")
    serial = payload[:18].split(b"\0", 1)[0].decode("ascii")
    if not re.fullmatch(r"(?:AT|QT)[A-Z0-9]{14}", serial) or not serial.startswith(model[:2]):
        raise ValueError("雷达序列号格式或型号与所选任务不符")
    return serial


def read_identity(model, profile):
    address = str(ipaddress.IPv4Address(profile["device_ip"]))
    local = str(ipaddress.IPv4Address(profile["host_ip"]))
    interface = source_interface(local)
    payload = query(address, 0x07, source_ip=local if local != "0.0.0.0" else None,
                    interface=interface)
    serial = decode_serial(payload, model)
    expected = profile.get("serial") or device_defaults(model)["serial"]
    if serial != expected:
        raise ValueError(f"雷达实测SN {serial} 与登记设备 {expected} 不符，禁止沿用旧校正文件")
    return dict(model=model, device_ip=address, host_ip=local, interface=interface,
                serial=serial, source="PTC inventory 0x07", inventory_hex=payload.hex())
