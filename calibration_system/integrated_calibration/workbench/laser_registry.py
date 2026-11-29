"""Pair-scoped candidates and explicit, versioned LiDAR activation.

Reading an old session never migrates or rewrites it. ``laser`` is a legacy
active fallback; new candidates and activations live in separate registries.
"""
from copy import deepcopy
import hashlib
import json
from pathlib import Path

import numpy as np

from .session import CAMERAS, read_json, digest, stamp
from .geometry import transform
from .dataset import locked as locked_operation

MODELS = ("AT128", "QT128")


def pair_key(camera, model):
    if camera not in CAMERAS or model not in MODELS:
        raise ValueError("未知相机或激光雷达")
    return f"{camera}_{model}"


def choices(session=None):
    return [dict(camera=camera, model=model, modes=["primary", "check"])
            for camera in CAMERAS for model in MODELS]


def dataset_fingerprint(session, camera, model, *, roles=("train", "validation"), verify_raw=False):
    """Content and selection provenance; does not create directories on read."""
    root = session.root / "laser" / pair_key(camera, model)
    from .dataset import dataset_revision
    values = {"dataset_revisions": {role: dataset_revision(session, "laser", pair_key(camera, model), role) for role in roles}}
    for role in roles:
        for scene in sorted((root / role).glob("scene_*")):
            if not scene.is_dir():
                continue
            files = {}
            for name in ("source.json", "raw_files.sha256.json", "capture_result.json",
                         "selection.json", "fast_calib_roi.json"):
                path = scene / name
                files[name] = digest(path) if path.exists() else None
            manifest = scene / "raw_files.sha256.json"
            raw_stats = {}
            excluded = (scene / "selection.json").exists() and read_json(scene / "selection.json").get("excluded")
            if manifest.exists() and not excluded:
                for name, expected in read_json(manifest).items():
                    path = (scene / name).resolve()
                    if not path.is_relative_to(scene.resolve()) or not path.is_file():
                        raise ValueError(f"原始数据缺失或越出场景：{scene.name}/{name}")
                    info = path.stat()
                    raw_stats[name] = [info.st_size, info.st_mtime_ns]
                    if verify_raw and digest(path) != expected:
                        raise ValueError(f"原始数据哈希不符：{scene.name}/{name}")
            files["raw_stat"] = raw_stats
            values[f"{role}/{scene.name}"] = files
    return hashlib.sha256(json.dumps(values, sort_keys=True).encode()).hexdigest()


def get_candidate(session, camera, model, version=None):
    versions = session.data.get("laser_edges", {}).get(pair_key(camera, model), {}).get("versions", [])
    if not versions:
        raise ValueError("此组合尚未生成候选外参")
    entry = next((e for e in reversed(versions) if version is None or e["version"] == version), None)
    if entry is None:
        raise ValueError("候选外参版本不存在")
    return deepcopy(entry)


def _fresh(session, camera, model, entry, *, verify_raw=False):
    from .lidar_jobs import profile_snapshot
    session.resolve(entry["result"])
    session.intrinsic(camera, require_current=True)
    if entry.get("board", {}) != session.data.get("board", {}):
        raise ValueError("候选外参的标定板几何参数已变化")
    if entry.get("intrinsic") != session.data["intrinsics"].get(camera):
        raise ValueError("候选外参的内参版本已过期")
    if entry.get("profile") != profile_snapshot(session.data["lidar"][model]):
        raise ValueError("候选外参的雷达配置已变化")
    edge = session.data.get("laser_edges", {}).get(pair_key(camera, model), {})
    if entry.get("dataset_revision", 0) != edge.get("dataset_revision", 0):
        raise ValueError("数据集已变化，需重新求解/验证")
    if entry.get("training_dataset") != dataset_fingerprint(session, camera, model, roles=("train",), verify_raw=verify_raw):
        raise ValueError("数据集已变化，需重新求解/验证")
    return entry


def qa(session, camera, model, version=None):
    try:
        entry = get_candidate(session, camera, model, version)
    except ValueError as exc:
        return dict(status="missing", accepted=False, reason=str(exc), camera=camera, model=model)
    try:
        _fresh(session, camera, model, entry)
        _local_transform(session, camera, model, entry)
        if entry.get("validation_report"):
            session.resolve(entry["validation_report"])
        if entry.get("validation_stale"):
            raise ValueError("验证数据集已变化，需重新验证")
        if (entry.get("validation_count", 0) > 0 or entry.get("validation_report")) and entry.get("validation_dataset", entry.get("dataset")) != dataset_fingerprint(session, camera, model):
            raise ValueError("验证数据集已变化，需重新验证")
    except (ValueError, OSError, KeyError) as exc:
        return dict(status="stale", accepted=False, reason=str(exc), **entry)
    accepted = bool(entry.get("validation_accepted"))
    return dict(**entry, status="validated" if accepted else "pending_or_failed", accepted=accepted)


def register_candidate(session, camera, model, result, **metadata):
    key = pair_key(camera, model)
    edge = session.data.setdefault("laser_edges", {}).setdefault(key, dict(versions=[], dataset_revision=0))
    entry = dict(version=stamp(), result=deepcopy(result), camera=camera, model=model,
                 intrinsic=deepcopy(session.data["intrinsics"][camera]),
                 board=deepcopy(session.data.get("board", {})),
                 dataset=dataset_fingerprint(session, camera, model),
                 training_dataset=dataset_fingerprint(session, camera, model, roles=("train",)),
                 dataset_revision=edge.get("dataset_revision", 0), **metadata)
    edge["versions"].append(entry)
    return deepcopy(entry)


def record_validation(session, camera, model, version, report, summary):
    selected = get_candidate(session, camera, model, version)
    _fresh(session, camera, model, selected)
    for entry in session.data["laser_edges"][pair_key(camera, model)]["versions"]:
        if entry["version"] == selected["version"]:
            entry.update(deepcopy(summary), validation_report=deepcopy(report),
                         validation_dataset=dataset_fingerprint(session, camera, model), validation_stale=False,
                         qa_status="独立验证通过·待人工验收" if summary.get("validation_accepted") else "独立验证未通过")
            return


@locked_operation
def mark_dataset_stale(session, camera, model, *, reason, role=None, save=True):
    edge = session.data.setdefault("laser_edges", {}).setdefault(pair_key(camera, model), dict(versions=[]))
    if role not in (None, "train", "validation"):
        raise ValueError("无效的数据角色")
    if role != "validation":
        edge["dataset_revision"] = edge.get("dataset_revision", 0) + 1
    for entry in edge["versions"]:
        entry["validation_accepted"] = False
        entry["validation_stale"] = True
        entry["qa_status"] = "数据集已变化，需重新求解/验证"
    edge["stale_reason"] = str(reason)
    edge["changed_at"] = stamp()
    if save:
        session.save()
    return deepcopy(edge)


def active_entry(session, model):
    if model not in MODELS:
        raise ValueError("未知激光雷达")
    current = session.data.get("laser_active", {}).get(model)
    if current:
        return deepcopy(current)
    legacy = session.data.get("laser", {}).get(model)
    if not legacy:
        raise ValueError(f"{model} 尚无已激活外参")
    return dict(deepcopy(legacy), camera="cam1", model=model, legacy=True)


def _local_transform(session, camera, model, entry):
    value = read_json(session.resolve(entry["result"]))
    profile = session.data["lidar"][model]
    if (value.get("camera_serial") != CAMERAS[camera] or value.get("lidar_id") != model or
            value.get("source_frame") != profile["frame"] or value.get("translation_unit") != "m"):
        raise ValueError("外参结果设备、坐标系或单位不符")
    return transform(value["T_camera_from_lidar"])


def verify_legacy_inputs(session, camera, model, value, *, verify_raw=False):
    """Historical results have no revision snapshot: inspect their recorded groups."""
    from .lidar_jobs import validate_scene_source
    for item in value.get("scenes", []):
        name, index = item.get("scene"), item.get("index")
        if not isinstance(name, str) or name in (".", "..") or "/" in name or "\\" in name:
            raise ValueError("历史结果中的场景路径无效")
        role = "validation" if index in value.get("held_out", []) else "train"
        scene = session.root / "laser" / pair_key(camera, model) / role / name
        validate_scene_source(session, camera, model, scene)
        selection = scene / "selection.json"
        if selection.exists() and read_json(selection).get("excluded"):
            raise ValueError("历史结果所用场景已排除，需重新求解/验证")
        for relative, expected in read_json(scene / "raw_files.sha256.json").items():
            path = (scene / relative).resolve()
            if not path.is_relative_to(scene.resolve()) or not path.is_file():
                raise ValueError("历史结果原始数据缺失或路径无效")
            if verify_raw and digest(path) != expected:
                raise ValueError("历史结果原始数据哈希不符")


def legacy_local_inputs(session, camera, model, entry, *, verify_raw=False):
    """Prove a historic local FAST result without depending on graph acceptance."""
    from .dataset import result_dataset_current
    from .roi_jobs import validate_confirmed
    from calibration_system.integrated_calibration.tools.cam1_at128p.camera_identity import resolve_camera_identity
    current = session.intrinsic(camera)
    current_ref = session.data["intrinsics"][camera]
    if not result_dataset_current(session, current_ref):
        raise ValueError("历史外参依赖的相机内参训练数据已变化")
    historical = (entry.get("visual") or {}).get("intrinsics", {}).get(camera)
    if not historical:
        raise ValueError("历史外参缺少可核实的内参指纹，不能自动兼容")
    session.resolve(historical)
    value = read_json(session.resolve(entry["result"]))
    original = Path(value.get("intrinsics_path") or "")
    original = original if original.is_absolute() else session.root / original
    original = original.resolve()
    if (not value.get("intrinsics_path") or not original.is_relative_to(session.root.resolve()) or
            not original.is_file() or digest(original) != historical["sha256"] or
            historical["sha256"] != current_ref["sha256"]):
        raise ValueError("历史外参使用的内参内容与当前相机不一致")
    camera_data = read_json(current)
    if camera_data.get("camera_serial") != CAMERAS[camera]:
        raise ValueError("历史外参内参的相机身份不符")
    listed = value.get("scenes", [])
    training = value.get("actually_used_by_official_multi", [])
    indices = [item.get("index") for item in listed]
    if (not training or not listed or len(indices) != len(set(indices)) or
            not set(training).issubset(set(indices))):
        raise ValueError("历史外参缺少可核实的训练场景清单")
    # Selected-scene provenance binds source bytes and raw-manifest SHA through
    # the original immutable board approval, including its physical dimensions.
    verify_legacy_inputs(session, camera, model, value, verify_raw=False)
    count = 0
    for item in listed:
        if item["index"] not in training:
            continue
        path = session.root / "laser" / pair_key(camera, model) / "train" / item["scene"]
        capture = read_json(path / "capture_result.json")
        if capture.get("status") != "CAPTURE_OK_NOT_CALIBRATED":
            raise ValueError("历史训练场景采集不完整")
        try:
            resolve_camera_identity([path], camera_data, CAMERAS[camera])
        except RuntimeError as exc:
            raise ValueError(str(exc)) from exc
        roi = read_json(path / "fast_calib_roi.json")
        if not roi.get("reviewed") or roi.get("method") != "automatic_board_proposal":
            raise ValueError("历史训练场景缺少可核实的板面/板尺寸记录")
        validate_confirmed(session, camera, model, path, roi, verify_raw=verify_raw)
        approved = read_json(session.resolve(roi["proposal"]))["inputs"]
        if approved.get("intrinsic", {}).get("sha256") != historical["sha256"]:
            raise ValueError("历史板面使用的内参指纹不一致")
        if item.get("roi") is not None and any(roi.get(key) != v for key, v in item["roi"].items()):
            raise ValueError("历史训练板面范围与求解记录不一致")
        count += 1
    return dict(intrinsic=deepcopy(current_ref), historical_intrinsic=deepcopy(historical),
                camera_serial=CAMERAS[camera], board=deepcopy(session.data.get("board")),
                training_scenes_verified=count, raw_payload_verified=bool(verify_raw))


def candidate_transform(session, camera, model, version=None, *, verify_raw=True):
    entry = _fresh(session, camera, model, get_candidate(session, camera, model, version), verify_raw=verify_raw)
    return dict(entry, T_camera_from_lidar=_local_transform(session, camera, model, entry).tolist())


def effective_active(session, camera, model, *, verify_raw=False):
    pair_key(camera, model)
    from .lidar_jobs import profile_snapshot
    from .vision import visual_result
    entry = active_entry(session, model)
    source = entry["camera"]
    if entry.get("profile") != profile_snapshot(session.data["lidar"][model]):
        raise ValueError(f"{model} 已激活外参雷达配置已变化")
    local_inputs = None
    if entry.get("legacy"):
        local_inputs = legacy_local_inputs(session, source, model, entry, verify_raw=verify_raw)
    else:
        _fresh(session, source, model, entry, verify_raw=verify_raw)
        if entry.get("validation_accepted") and entry.get("validation_dataset", entry.get("dataset")) != dataset_fingerprint(session, source, model):
            entry["validation_accepted"] = False
            entry["qa_status"] = "验证数据已变化·需重新验证"
        if source != "cam1" and entry.get("visual") != session.data.get("visual"):
            raise ValueError(f"{model} 激活时的视觉网络版本已过期")
    matrix = _local_transform(session, source, model, entry)
    composition = None
    if camera != source:
        poses = visual_result(session)["poses"]
        matrix = np.linalg.inv(transform(poses[camera])) @ transform(poses[source]) @ matrix
        composition = dict(local_result=deepcopy(entry["result"]), source_camera=source,
                           target_camera=camera, visual=deepcopy(session.data["visual"]),
                           equation="T_target_from_lidar = inv(T_root_from_target) @ T_root_from_source_camera @ T_source_camera_from_lidar")
    return dict(entry, target_camera=camera, T_camera_from_lidar=matrix.tolist(),
                scope="composed" if composition else "local", composition_inputs=composition,
                local_inputs=local_inputs,
                diagnostic=bool(entry.get("diagnostic", False)))


@locked_operation
def activate(session, camera, model, version=None, *, allow_diagnostic=False):
    from .vision import visual_result
    entry = _fresh(session, camera, model, get_candidate(session, camera, model, version), verify_raw=True)
    dataset_fingerprint(session, camera, model, verify_raw=True)
    _local_transform(session, camera, model, entry)
    state = qa(session, camera, model, entry["version"])
    if state["status"] == "stale" or not state["accepted"] and not allow_diagnostic:
        raise ValueError("候选外参未通过当前独立验证；诊断激活必须显式启用")
    if camera != "cam1":
        visual_result(session)
    activation = dict(entry, activated_at=stamp(), diagnostic=not state["accepted"],
                      qa_status="独立验证通过·待人工验收" if state["accepted"] else "诊断使用·未通过独立验证",
                      visual=deepcopy(session.data.get("visual")))
    previous = session.data.get("laser_active", {}).get(model)
    if previous:
        session.data.setdefault("laser_activation_history", []).append(deepcopy(previous))
    session.data.setdefault("laser_active", {})[model] = activation
    session.save()
    return deepcopy(activation)
