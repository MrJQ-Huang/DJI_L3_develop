"""Read-only camera identity checks, independent of ROS, Qt and vendor SDKs."""

import json
import re
from pathlib import Path


LEGACY_CAM1_SERIAL = "DB2189859"


def _read_json(path):
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise RuntimeError(f"无法读取相机身份元数据 {path}：{exc}") from exc
    if not isinstance(data, dict):
        raise RuntimeError(f"相机身份元数据必须是 JSON 对象：{path}")
    return data


def _serial_from_data(data, source):
    values = {str(data[key]).strip() for key in ("camera_serial", "serial")
              if data.get(key) is not None and str(data[key]).strip()}
    if len(values) > 1:
        raise RuntimeError(f"同一元数据中相机序列号冲突：{source}：{sorted(values)}")
    return next(iter(values), None)


def _scene_serial(scene):
    values = set()
    for name in ("image.json", "capture_result.json"):
        path = Path(scene) / name
        if path.is_file():
            serial = _serial_from_data(_read_json(path), path)
            if serial:
                values.add(serial)
    if len(values) > 1:
        raise RuntimeError(f"场景相机序列号冲突：{scene}：{sorted(values)}")
    return next(iter(values), None)


def target_frame_for_serial(serial):
    serial = str(serial or "").strip()
    if not re.fullmatch(r"[A-Za-z0-9_-]+", serial):
        raise RuntimeError("相机序列号为空或包含不安全字符，无法生成光学坐标系名称")
    if serial == LEGACY_CAM1_SERIAL:
        return "cam1_optical_frame"
    return f"camera_{serial}_optical_frame"


def _check_capture_geometry(scene, intrinsics):
    path = Path(scene) / "image.json"
    if not path.is_file():
        return
    image = _read_json(path)
    if (image.get("camera_model") and intrinsics.get("camera_model") and
            image["camera_model"] != intrinsics["camera_model"]):
        raise RuntimeError(f"{path} 的相机型号与内参不一致")
    size = intrinsics.get("image_size")
    if size is None and "image_width" in intrinsics and "image_height" in intrinsics:
        size = [intrinsics["image_width"], intrinsics["image_height"]]
    frame = image.get("frame") or {}
    if size and frame.get("width") and frame.get("height"):
        if tuple(map(int, size)) != (int(frame["width"]), int(frame["height"])):
            raise RuntimeError(f"{path} 的分辨率与内参不一致")
    current = image.get("settings") or {}
    original = intrinsics.get("camera_settings") or {}
    for key in ("OffsetX", "OffsetY", "BinningHorizontal", "BinningVertical",
                "DecimationHorizontal", "DecimationVertical"):
        if key in current and key in original and int(current[key]) != int(original[key]):
            raise RuntimeError(f"{path} 的 {key} 与内参标定时不一致")


def resolve_camera_identity(scenes, intrinsics_data, serial=None, allow_legacy_identity=False):
    """Require one camera across scene metadata, selected device and intrinsics.

    Missing historical metadata is never inferred from directory names. An
    explicit serial plus a separate legacy acknowledgement can attest missing
    identities, but can never override a recorded mismatch.
    """
    selected = str(serial or "").strip() or None
    known = set()
    missing = []
    for scene in scenes:
        recorded = _scene_serial(scene)
        _check_capture_geometry(scene, intrinsics_data)
        if recorded:
            known.add(recorded)
        else:
            missing.append(f"{Path(scene).name} 缺少相机序列号")
    if len(known) > 1:
        raise RuntimeError(f"会话混用了不同相机：{sorted(known)}；请按序列号拆分会话")
    intrinsic_serial = _serial_from_data(intrinsics_data, "intrinsics.json")
    if intrinsic_serial:
        known.add(intrinsic_serial)
    else:
        missing.append("内参缺少相机序列号")
    if selected:
        known.add(selected)
    if len(known) > 1:
        raise RuntimeError(f"所选相机、会话与内参序列号不匹配：{sorted(known)}")
    if missing and not (selected and allow_legacy_identity):
        raise RuntimeError(
            "；".join(missing) + "。不能从目录名称推测设备。请补齐可核实元数据；"
            "仅在已人工确认历史数据来源时使用 --serial <序列号> --allow-legacy-identity")
    resolved = next(iter(known), None)
    if resolved is None:
        raise RuntimeError("无法确定相机序列号")
    return {
        "camera_serial": resolved,
        "target_frame": target_frame_for_serial(resolved),
        "identity_verified": not missing,
        "identity_notes": (["以下缺失身份由用户显式确认，未由文件元数据核验：", *missing]
                           if missing else ["会话与内参中的相机序列号一致；未从路径推测设备身份"]),
    }


def validate_session_identity(session, intrinsics, expected_serial=None, allow_legacy_identity=False):
    """GUI/CLI preflight accepting a session directory and intrinsics path."""
    root = Path(session).expanduser()
    scenes = sorted(item for item in root.glob("scene_*") if item.is_dir())
    if not scenes:
        raise RuntimeError(f"会话没有 scene_* 采集数据：{root}")
    data = _read_json(Path(intrinsics).expanduser())
    return resolve_camera_identity(scenes, data, expected_serial, allow_legacy_identity)


def validate_capture_session(session, serial):
    """Prevent appending another device to a session, without altering data."""
    selected = str(serial or "").strip()
    target_frame_for_serial(selected)
    for scene in sorted(Path(session).expanduser().glob("scene_*")):
        if not scene.is_dir():
            continue
        recorded = _scene_serial(scene)
        if not recorded:
            raise RuntimeError(f"已有场景 {scene.name} 缺少相机序列号；请核实历史数据或选择新的会话目录")
        if recorded != selected:
            raise RuntimeError(f"已有会话相机为 {recorded}，当前选择 {selected}；请为不同相机选择新的会话目录")
    return selected
