"""Display-only session names and a read-only, session-local file inventory.

Catalog paths are absolute original paths. ``active`` means referenced by the
current session registry, not accepted, fresh, or hash-verified. ``None`` means
the registry cannot establish which result is current. Only bounded output JSON
metadata is read; original images and raw LiDAR payloads are never opened.
"""
from datetime import datetime
import json
import os
from pathlib import Path
import re
import tempfile
import unicodedata

from .names import group_index, parse_visual


DISPLAY_FILE = ".session_display.json"
CATEGORY_LABELS = {
    "intrinsics": "内参采集", "edges": "双目外参采集", "laser": "雷视采集",
    "results/intrinsics": "内参结果", "results/stereo": "双目外参结果",
    "results/laser": "雷视外参结果", "results/visual": "视觉网络结果",
    "results": "其他结果", "reports": "验证 / 投影报告", "exports": "参数导出",
    "diagnostics": "诊断 / 求解历史", "derived": "派生变换（非独立标定）",
}
MAX_METADATA_BYTES = 256 * 1024
_CAMERA = re.compile(r"(?<![a-zA-Z0-9])cam(?:10|[1-9])(?!\d)")
_ROLES = {"train": "训练", "validation": "验证"}
_REPORT_KINDS = {
    "intrinsic_validation": "内参独立验证", "stereo_validation": "双目外参独立验证",
    "graph_validation": "视觉网络独立验证", "projection": "雷视投影",
}


def _validated_title(title):
    if not isinstance(title, str):
        raise ValueError("会话名称必须是文字")
    if any(c in "/\\" or unicodedata.category(c).startswith("C") for c in title):
        raise ValueError("会话名称不能包含路径分隔符或控制字符")
    title = title.strip()
    if not title or len(title) > 64:
        raise ValueError("会话名称须为 1–64 个字符")
    return title


def session_title(session):
    """Read independent display metadata; never modify or migrate the session."""
    path = Path(session.root) / DISPLAY_FILE
    try:
        if not path.is_symlink() and path.stat().st_size <= 64 * 1024:
            data = json.loads(path.read_text(encoding="utf-8"))
            if isinstance(data, dict):
                return _validated_title(data.get("friendlyname"))
    except (OSError, ValueError, UnicodeError):
        pass
    name = Path(session.root).name
    match = re.fullmatch(r"rig10_dual_lidar_(\d{8})_\d{6}(?:_\d+)?", name)
    if match:
        try:
            date = datetime.strptime(match[1], "%Y%m%d").strftime("%Y-%m-%d")
            return f"十相机双激光标定 · {date}"
        except ValueError:
            pass
    return name


def set_session_title(session, title):
    """Atomically write only .session_display.json; return the trimmed title."""
    title = _validated_title(title)
    root = Path(session.root)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile("w", encoding="utf-8", dir=root,
                                         prefix=".session_display_", suffix=".tmp",
                                         delete=False) as stream:
            temporary = Path(stream.name)
            json.dump({"friendlyname": title}, stream, ensure_ascii=False, indent=2)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, root / DISPLAY_FILE)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
    return title


def _safe_path(root, value):
    """Keep lexical original paths, reject traversal and escaping symlinks."""
    try:
        if not isinstance(value, (str, os.PathLike)) or not os.fspath(value) or "\0" in os.fspath(value):
            return None
        path = Path(value)
        if ".." in path.parts:
            return None
        path = path if path.is_absolute() else root / path
        if path.is_relative_to(root) and path.resolve().is_relative_to(root):
            return path
    except (TypeError, ValueError, OSError, RuntimeError):
        pass
    return None


def _children(root, folder):
    if _safe_path(root, folder) is None or folder.is_symlink():
        return []
    try:
        return sorted((p for p in folder.iterdir()
                       if not p.name.startswith(".") and not p.is_symlink()),
                      key=lambda p: p.name)
    except OSError:
        return []


def _files(root, folder, *, skip_raw=False):
    """Walk only metadata/output trees, never raw capture payload trees."""
    for path in _children(root, folder):
        if path.is_dir():
            if skip_raw and (path.name.lower() in ("pointcloud", "raw", "images") or path.name.startswith("scene_")):
                continue
            yield from _files(root, path, skip_raw=skip_raw)
        elif path.is_file():
            yield path


def _device(*values):
    text = " ".join(str(v) for v in values if v)
    # Preserve pair order: cam10_cam1 describes a different transform direction
    # from cam1_cam10, even though both involve the same cameras.
    cameras = list(dict.fromkeys(_CAMERA.findall(text)))
    models = [model for model in ("AT128", "QT128") if model in text.upper()]
    return "_".join(cameras + models) or "全设备"


def _current_references(root, data):
    """Normalize registry heads, never infer activation or QA from filenames."""
    paths = set()
    unknown = set()

    def register(entry, device):
        value = entry
        if isinstance(entry, dict):
            value = entry.get("result", entry)
        if isinstance(value, dict):
            value = value.get("path")
        path = _safe_path(root, value)
        if path is not None and path.exists():
            paths.add(path)
        else:
            unknown.add(device)
        if isinstance(entry, dict) and entry.get("validation_report"):
            register(entry["validation_report"], device)

    for kind in ("intrinsics", "stereo"):
        registry = data.get(kind) or {}
        if isinstance(registry, dict):
            for device, entry in registry.items():
                register(entry, device)
        else:
            unknown.add("*")
    if data.get("visual"):
        register(data["visual"], "*")
    active = data.get("laser_active") or {}
    legacy = data.get("laser") or {}
    if not isinstance(active, dict) or "path" in active or "result" in active:
        # Some old documents contain a single reference instead of a model map.
        register(active, "*")
    elif isinstance(legacy, dict):
        for model in set(active) | set(legacy):
            register(active.get(model) or legacy.get(model), model)
    else:
        unknown.add("*")
    reports = data.get("reports") or []
    if isinstance(reports, (list, tuple)):
        for entry in reports:
            register(entry, "*")
    else:
        unknown.add("*")
    return paths, unknown


def _small_json(root, path):
    """Read at most 256 KiB of output metadata, including if a file grows."""
    try:
        if (_safe_path(root, path) is not None and path.suffix.lower() == ".json"
                and path.is_file() and path.stat().st_size <= MAX_METADATA_BYTES):
            with path.open("rb") as stream:
                content = stream.read(MAX_METADATA_BYTES + 1)
            if len(content) <= MAX_METADATA_BYTES:
                value = json.loads(content.decode("utf-8"))
                if isinstance(value, dict):
                    return value
    except (OSError, ValueError, UnicodeError, RecursionError):
        pass
    return {}


def _metadata_device(value):
    source = value.get("source") or {}
    source = source.get("path", "") if isinstance(source, dict) else source
    validation = value.get("validation_inputs")
    validation = validation if isinstance(validation, dict) else {}
    return _device(value.get("target_camera"), value.get("source_camera"), value.get("target"),
                   value.get("camera"), value.get("edge"), value.get("selected_camera"),
                   validation.get("camera"), value.get("lidar_id"), value.get("model"), source)


def _purpose(value, default):
    if value.get("status") == "FIXED_TRANSFORM_VALIDATION":
        return "雷视固定外参独立验证"
    kind = value.get("kind")
    return _REPORT_KINDS.get(kind, default) if isinstance(kind, str) else default


def _is_derived(value):
    kind = value.get("kind")
    return isinstance(kind, str) and kind.startswith("derived")


def _report_context(root, path):
    # Camera identities are absent from legacy report names. Read only these
    # small documents; their QA flags never determine current registration.
    value = _small_json(root, path)
    device = _metadata_device(value)
    return (device if device != "全设备" else _device(path.name),
            _purpose(value, "验证 / 投影报告"))


def build_catalog(session):
    """Return dictionaries with category, device, label, path, active.

    Visual captures expose their original image/metadata files and role folders;
    LiDAR captures expose one scene directory each, without expanding bags.
    Small output metadata identifies validation and derived results. No raw
    payload reads or file hashing are performed.
    """
    root = Path(session.root).resolve()
    data = session.data
    current, unknown = _current_references(root, data)
    # Precompute ancestors once rather than comparing every row to every ref.
    referenced_dirs = {parent for path in current for parent in path.parents
                       if parent.is_relative_to(root)}
    entries = {}

    def add(category, device, label, path):
        path = _safe_path(root, path)
        if path is None or not path.exists():
            return
        active = path in current or (path.is_dir() and path in referenced_dirs)
        if category in ("diagnostics", "derived"):
            active = None if active else False
        elif not active and ("*" in unknown or any(d in device.split("_") or d == device for d in unknown)):
            active = None
        entries[str(path)] = dict(category=category, device=device, label=label,
                                 path=str(path), active=active)

    serials = {str(serial): camera for camera, serial in (data.get("cameras") or {}).items()}
    for kind, title in (("intrinsics", "内参"), ("edges", "双目外参"), ("laser", "雷视")):
        for device_dir in _children(root, root / kind):
            if not device_dir.is_dir():
                continue
            device = _device(device_dir.name)
            for role, purpose in _ROLES.items():
                base = device_dir / role
                if not base.is_dir() or _safe_path(root, base) is None:
                    continue
                prefix = f"{title} {device.replace('_', '-')} · {purpose}"
                add(kind, device, prefix + " · 采集目录", base)
                children = _children(root, base)
                if kind == "laser":
                    scenes = [p for p in children if p.is_dir() and p.name.startswith("scene_")]
                    for index, scene in enumerate(scenes, 1):
                        number = group_index(scene.name) or index
                        add(kind, device, f"{prefix} · 第{number:03d}组 · {scene.name}", scene)
                    continue
                paths = []
                for child in children:
                    if child.is_file():
                        paths.append(child)
                    elif child.is_dir():
                        # Stereo cameras are stored one level below the role.
                        paths.extend(p for p in _children(root, child) if p.is_file())
                        add(kind, device, prefix + " · " + serials.get(child.name, child.name) + "目录", child)
                for path in paths:
                    parsed = parse_visual(path)
                    if not parsed or path.suffix.lower() not in (".png", ".json", ".jpg", ".jpeg"):
                        continue
                    camera = parsed.get("camera") or serials.get(path.parent.name, "")
                    file_kind = "元信息" if path.suffix.lower() == ".json" else "原图"
                    add(kind, device, f"{prefix} · 第{parsed['index']:03d}组 · {camera} {file_kind}".strip(), path)

    for path in _files(root, root / "results"):
        if path.suffix.lower() != ".json":
            continue
        parts = path.relative_to(root / "results").parts
        category = f"results/{parts[0]}" if f"results/{parts[0]}" in CATEGORY_LABELS else "results"
        device = _device(*parts)
        value = _small_json(root, path)
        purpose = _purpose(value, "标定结果（用途未核验）")
        if value.get("status") == "FIXED_TRANSFORM_VALIDATION" or value.get("kind") in tuple(_REPORT_KINDS):
            category = "reports"
        if _is_derived(value):
            category, purpose = "derived", "派生变换 · 非独立测量，未作验收判定"
        if device == "全设备":
            device = _metadata_device(value)
        version = path.parent.name
        label = f"{CATEGORY_LABELS[category]} {device.replace('_', '-')} · {purpose} · {version} · {path.name}"
        add(category, device, label, path)

    report_paths = list(_files(root, root / "reports"))
    contexts = {p.with_suffix(""): _report_context(root, p) for p in report_paths if p.suffix.lower() == ".json"}
    for path in report_paths:
        device, purpose = contexts.get(path.with_suffix(""), (_device(path.name), "验证 / 投影报告"))
        if device == "全设备":
            # Projection images may append _board/_all_returns to the report stem.
            for suffix in ("_board_zoom", "_all_returns", "_board"):
                if path.stem.endswith(suffix):
                    device, purpose = contexts.get(path.with_name(path.stem[:-len(suffix)]), (device, purpose))
                    break
        add("reports", device, f"{purpose} {device.replace('_', '-')} · {path.name}", path)

    for bundle in _children(root, root / "exports"):
        if bundle.is_dir():
            add("exports", "全设备", f"参数导出 · 全设备 · 批次 {bundle.name}", bundle)
            paths = _files(root, bundle)
        else:
            paths = [bundle]
        for path in paths:
            device = _device(path.relative_to(root / "exports"))
            add("exports", device, f"参数导出 {device.replace('_', '-')} · {path.relative_to(root / 'exports')}", path)

    for tree in ("runs", "analysis"):
        for batch in _children(root, root / tree):
            if batch.is_dir():
                add("diagnostics", _device(batch.name), f"诊断 / 求解历史 · {tree}/{batch.name} · 未作验收判定", batch)
                paths = _files(root, batch, skip_raw=True)
            else:
                paths = [batch]
            for path in paths:
                if path.suffix.lower() not in (".json", ".png", ".jpg", ".jpeg", ".txt", ".log", ".yaml", ".csv"):
                    continue
                # Copied raw capture metadata is not interpreted as an output.
                raw_names = ("source.json", "image.json", "capture_result.json", "raw_files.sha256.json", "fast_calib_roi.json")
                value = {} if path.name in raw_names or parse_visual(path) else _small_json(root, path)
                category = "derived" if _is_derived(value) else "diagnostics"
                device = _metadata_device(value)
                if device == "全设备":
                    device = _device(path.relative_to(root / tree))
                purpose = "派生变换 · 非独立测量" if category == "derived" else "诊断 / 求解历史"
                add(category, device, f"{purpose} {device.replace('_', '-')} · {path.relative_to(root)} · 未作验收判定", path)

    # Explicit current references outside the conventional trees remain findable.
    for path in sorted(current):
        if str(path) not in entries:
            add("results", _device(path.relative_to(root)), "当前登记 · " + str(path.relative_to(root)), path)
    return sorted(entries.values(), key=lambda e: (list(CATEGORY_LABELS).index(e["category"]),
                                                   e["device"], e["path"]))
