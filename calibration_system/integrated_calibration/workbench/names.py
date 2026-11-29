"""Capture names and discovery shared by new and immutable legacy datasets."""
from pathlib import Path
import re

_CAMERA = r"cam(?:10|[1-9])"
_LEGACY = re.compile(r"^frame_(\d+)$")
_INTRINSIC = re.compile(rf"^intrinsic_({_CAMERA})_(train|validation)_(\d+)$")
_STEREO = re.compile(rf"^stereo_({_CAMERA})_({_CAMERA})_(train|validation)_(\d+)(?:_({_CAMERA}))?$")
_LIDAR = re.compile(rf"^scene_lidar_({_CAMERA})_(AT128|QT128)_(train|validation)_(\d+)$")


def _index(index):
    if isinstance(index, bool) or not isinstance(index, int) or index < 1:
        raise ValueError("采集组号必须为正整数")
    return index


def visual_filename(kind, device, role, index, camera=None, suffix=".png"):
    _index(index)
    if role not in ("train", "validation") or suffix not in (".png", ".json"):
        raise ValueError("无效的采集用途或文件类型")
    if kind == "intrinsics" and re.fullmatch(_CAMERA, device):
        return f"intrinsic_{device}_{role}_{index:06d}{suffix}"
    cameras = device.split("_")
    if (kind == "edges" and len(cameras) == 2 and cameras[0] != cameras[1] and
            all(re.fullmatch(_CAMERA, c) for c in cameras) and camera in cameras):
        return f"stereo_{device}_{role}_{index:06d}_{camera}{suffix}"
    raise ValueError("无效的标定相机或相机组合")


def lidar_scene_name(camera, model, role, index):
    _index(index)
    if not re.fullmatch(_CAMERA, camera) or model not in ("AT128", "QT128") or role not in ("train", "validation"):
        raise ValueError("无效的雷视采集组合")
    return f"scene_lidar_{camera}_{model}_{role}_{index:06d}"


def parse_visual(path):
    stem = Path(path).stem
    match = _LEGACY.fullmatch(stem)
    if match:
        return dict(id=stem, index=int(match[1]), legacy=True, kind=None, device=None, role=None, camera=None)
    match = _INTRINSIC.fullmatch(stem)
    if match:
        camera, role, number = match.groups()
        return dict(id=stem, index=int(number), legacy=False, kind="intrinsics", device=camera, role=role, camera=camera)
    match = _STEREO.fullmatch(stem)
    if match:
        first, second, role, number, camera = match.groups()
        if first == second or camera is not None and camera not in (first, second):
            return None
        return dict(id=f"stereo_{first}_{second}_{role}_{number}", index=int(number), legacy=False,
                    kind="edges", device=f"{first}_{second}", role=role, camera=camera)
    return None


def group_id(path):
    parsed = parse_visual(path)
    return parsed["id"] if parsed else Path(path).stem


def group_index(name):
    name = str(name)
    if name.startswith("rejected_"):name = name[len("rejected_"):]
    parsed = parse_visual(name)
    if parsed:
        return parsed["index"]
    match = _LIDAR.fullmatch(Path(name).name)
    return int(match[4]) if match else None


def visual_files(folder, *, recursive=True, suffixes=(".png", ".json")):
    folder = Path(folder)
    paths = folder.rglob("*") if recursive else folder.glob("*")
    result = []
    for path in paths:
        if (path.suffix.lower() not in suffixes or not path.is_file() or
                any(part.startswith(".") for part in path.relative_to(folder).parts)):
            continue
        parsed = parse_visual(path)
        if parsed and (parsed["legacy"] or parsed["kind"] != "edges" or parsed["camera"]):
            result.append(path)
    return sorted(result, key=lambda p:(group_index(p) or 0, group_id(p), str(p)))


def selection_path(folder, image, *, pair=None):
    """Both cameras of a new stereo group share one selection marker."""
    folder = Path(folder)
    base = folder.parent if pair is True or (pair is None and folder.parent.name in ("train", "validation") and folder.name not in ("train", "validation")) else folder
    return base / ".selections" / (group_id(image) + ".json")


def display_name(kind, device, role, index):
    title = {"intrinsics":"内参", "edges":"外参", "laser":"雷视"}[kind]
    return f"{title} {device.replace('_', '-')} {'训练' if role == 'train' else '测试'}{index:03d}"


def check_visual_context(path, *, kind=None, device=None, role=None, camera=None, metadata=None):
    """Names are provenance, never a way to relabel held-out images as training."""
    parsed = parse_visual(path)
    if parsed and not parsed['legacy']:
        expected = dict(kind=kind,device=device,role=role,camera=camera)
        for key,value in expected.items():
            if value is not None and parsed.get(key) != value:
                raise ValueError(f"采集文件名与标定任务/用途不符：{Path(path).name}（{key}）")
    if metadata is not None:
        if role is not None and metadata.get('role',role) != role:
            raise ValueError(f"采集训练/测试用途与目录不符：{Path(path).name}")
        if parsed and not parsed['legacy']:
            if metadata.get('camera_position',parsed['camera']) != parsed['camera']:
                raise ValueError(f"采集文件名与相机位置元信息不符：{Path(path).name}")
            if parsed['kind']=='edges' and metadata.get('pair_id') != parsed['index']:
                raise ValueError(f"采集文件名与外参组号不符：{Path(path).name}")
