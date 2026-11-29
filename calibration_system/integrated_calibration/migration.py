"""Independent session import and readable parameter copies, never source writes."""
import argparse
import fcntl
import os
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
from datetime import datetime

from .paths import DATA_ROOT, PROJECT_ROOT, RESOURCE_ROOT, relocate_document


def sha256(path):
    result = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(4 * 1024 * 1024), b""):
            result.update(chunk)
    return result.hexdigest()


def inventory(root):
    return {str(p.relative_to(root)): dict(size=p.stat().st_size, sha256=sha256(p))
            for p in sorted(Path(root).rglob("*"))
            if p.is_file() and p.name != ".workbench.lock"}


def import_session(source):
    source = Path(source).expanduser().resolve()
    if not (source / "session.json").is_file():
        raise ValueError("请选择包含session.json的会话")
    if source.is_relative_to(DATA_ROOT):
        raise ValueError("该目录已经属于集成系统，无需再次导入")
    if any(p.is_symlink() for p in source.rglob("*")):
        raise ValueError("源会话含符号链接，请先整理为完整独立数据再导入")
    destination = DATA_ROOT / "sessions" / source.name
    if destination.exists():
        raise FileExistsError(f"副本已存在，未覆盖：{destination}")
    destination.parent.mkdir(parents=True, exist_ok=True)
    before = inventory(source)
    required = sum(item["size"] for item in before.values())
    if shutil.disk_usage(destination.parent).free < required + 1024 ** 3:
        raise OSError("磁盘空间不足，需容纳完整会话及至少1GB余量")
    staging = Path(tempfile.mkdtemp(prefix=".import-", dir=destination.parent))
    try:
        # CoW where supported; ordinary independent copies otherwise. No hardlinks.
        subprocess.run(["cp", "-R", "--reflink=auto", "--no-preserve=ownership",
                        str(source) + "/.", str(staging)], check=True)
        (staging / ".workbench.lock").unlink(missing_ok=True)
        if inventory(staging) != before or inventory(source) != before:
            raise ValueError("复制校验失败或源会话正在变化；保留源数据，不登记副本")
        roots = {str(source)}
        if source.is_relative_to(PROJECT_ROOT):
            roots.add(str(Path("/workspace") / source.relative_to(PROJECT_ROOT)))
        info = dict(schema=1, imported_at=datetime.now().isoformat(),
                    source_roots=sorted(roots),
                    driver_roots=[str(PROJECT_ROOT / "drivers/hesai_at128"),
                                  "/workspace/drivers/hesai_at128"],
                    file_count=len(before), total_bytes=required,
                    verification="all_source_and_copy_file_sha256_equal",
                    files=before,
                    note="Original bytes preserved. Absolute paths are relocated in memory only.")
        (staging / "migration.json").write_text(json.dumps(info, ensure_ascii=False, indent=2))
        staging.chmod(0o755)
        staging.rename(destination)
    except BaseException:
        shutil.rmtree(staging, ignore_errors=True)
        raise
    refresh_parameter_catalog(destination)
    return str(destination)


class CatalogChangedError(ValueError):
    """The source changed during classification; discard this publication and retry."""


def catalog_signature(root):
    """GUI-safe metadata signature; does not hash/copy any calibration payload."""
    root = Path(root)
    result = []
    for name in ("session.json", ".dataset_revisions.json", ".dataset_result_versions.json"):
        try:
            info = (root / name).stat()
            result.append((name, info.st_size, info.st_mtime_ns, info.st_ino))
        except FileNotFoundError:
            result.append((name, None, None, None))
    return tuple(result)


def refresh_parameter_catalog(session_root):
    from .workbench.session import Session
    from .paths import DATA_ROOT as owned_data_root
    session = Session(session_root)  # Reject invalid/unowned sources before creating outputs.
    if not session.root.is_relative_to(owned_data_root / "sessions"):
        raise ValueError("分类来源不属于当前集成数据目录")
    base = owned_data_root / "parameters" / session.root.name
    base.mkdir(parents=True, exist_ok=True)
    # This lock protects only the expendable catalogue, never sensor operations.
    with (base / ".catalog.lock").open("a") as stream:
        fcntl.flock(stream.fileno(), fcntl.LOCK_EX)
        return _refresh_parameter_catalog(session.root, base)


def _refresh_parameter_catalog(session_root, base):
    from .workbench.session import Session, atomic_json, read_json
    signature = catalog_signature(session_root)
    session = Session(session_root)
    previous_path = base / "manifest.json"
    previous = read_json(previous_path) if previous_path.exists() else {}
    previous_records = {(r["file"], r["kind"]): r for r in previous.get("records", [])}
    records = []
    generated_at = datetime.now().isoformat()
    catalog_version = datetime.now().strftime("%Y%m%d_%H%M%S_%f")

    def copy(ref, category, identity, kind, qa=None):
        original = session.resolve(ref)
        # Version named from the immutable archive; no flattening of history.
        target = base / category / identity / original.parent.name / original.name
        target.parent.mkdir(parents=True, exist_ok=True)
        if not target.exists():
            temporary = target.with_name("." + target.name + ".copying")
            try:
                shutil.copy2(original, temporary)
                if sha256(temporary) != ref["sha256"]:
                    raise ValueError("分类参数复制校验失败")
                os.replace(temporary, target)
            finally:
                temporary.unlink(missing_ok=True)
        elif sha256(target) != sha256(original):
            raise ValueError(f"分类参数副本被修改：{target}")
        name = str(target.relative_to(base))
        old = previous_records.get((name, kind), {})
        history = list(old.get("qa_history", []))
        if "qa" in old and not history:
            history.append(dict(recorded_at=previous.get("generated_at"), qa=old["qa"]))
        if not history or history[-1]["qa"] != qa:
            history.append(dict(recorded_at=generated_at, qa=qa))
        records.append(dict(category=category, device=identity, kind=kind,
                            file=name, source=ref, qa=qa, qa_history=history,
                            present_in_session=True))

    for camera, ref in session.data["intrinsics"].items():
        copy(ref, "intrinsics", f"{camera}_{session.data['cameras'][camera]}", "measured")
    for edge, entry in session.data["stereo"].items():
        copy(entry["result"], "extrinsics/camera_camera", edge, "measured")
    visual = session.data.get("visual")
    if visual:
        copy(visual["result"], "extrinsics/visual_network", "cam1_reference", "composed",
             visual.get("validation_scope"))
    from .workbench.laser_registry import active_entry, effective_active, qa as candidate_qa, MODELS
    active = {model: active_entry(session, model) for model in MODELS
              if model in session.data.get("laser_active", {}) or model in session.data.get("laser", {})}
    # Legacy measured files remain catalogued even after a new active is selected.
    for model, entry in session.data["laser"].items():
        copy(entry["result"], "extrinsics/camera_lidar", f"cam1_{model}", "measured",
             dict(validation_accepted=entry.get("validation_accepted"), qa_status=entry.get("qa_status"),
                  input_versions_current=entry.get("visual") == session.data.get("visual")))
    for key, edge in session.data.get("laser_edges", {}).items():
        camera, model = key.split("_", 1)
        for entry in edge.get("versions", []):
            state = candidate_qa(session, camera, model, entry["version"])
            copy(entry["result"], "extrinsics/camera_lidar", key, "measured_candidate",
                 dict(status=state["status"], accepted=state["accepted"], version=entry["version"],
                      active=active.get(model, {}).get("result") == entry["result"]))
    for ref in session.data["reports"]:
        report = read_json(session.resolve(ref))
        if report.get("status") == "FIXED_TRANSFORM_VALIDATION":
            camera = report["validation_inputs"]["camera"]
            copy(ref, "validation/camera_lidar", f"{camera}_{report['lidar_id']}", "fixed_transform_check")
        else:
            identity = report.get("camera", report.get("edge", "network"))
            copy(ref, "validation/vision", identity, report.get("kind", "report"), report.get("accepted"))
    from .workbench.lidar_jobs import all_poses
    from .workbench.geometry import relative
    reason = ""
    try:
        poses = all_poses(session)
        derived = {f"{a}_from_{b}": relative(poses, a, b).tolist()
                   for a in poses for b in poses if a != b}
    except (ValueError, KeyError, OSError) as exc:
        poses, derived = {}, {}
        reason = str(exc)
    used_primary = {m: e["result"] for m, e in active.items() if m in poses}
    used_visual = visual if poses else None
    active_qa = {}
    for model in used_primary:
        entry = effective_active(session, "cam1", model)
        active_qa[model] = {key: entry.get(key) for key in
                            ("camera", "version", "diagnostic", "validation_accepted", "qa_status")}
    missing = [m for m in ("AT128", "QT128") if m not in poses]
    status = "unavailable" if not derived else "partial" if missing else "ready"
    if status == "unavailable":
        reason = reason or "当前没有可组合的有效设备位姿"
    elif missing:
        reason = "仅生成可用设备的变换；缺少已激活外参：" + "、".join(missing)
    current = dict(
        root="cam1", translation_unit="m", equation="p_target = T_target_from_source @ p_source",
        kind="derived_not_independent_measurement", status=status, reason=reason,
        catalog_version=catalog_version, generated_at=generated_at, source_snapshot=signature,
        visual=used_visual, requested_visual=visual, primary=used_primary,
        requested_primary={m:e["result"] for m,e in active.items()},
        relative=derived, active_qa=active_qa,
        qa_status="不可组合；无当前统一外参" if not derived else
            "包含诊断或验证未通过的已激活参数；不代表独立验收" if any(
                e.get("diagnostic") or e.get("validation_accepted") is False for e in active_qa.values()) else
            "继承实际使用输入的验证限制；不代表独立验收")
    # New unactivated candidates are deliberately absent from composition inputs.
    inputs = dict(visual=(used_visual or {}).get("result"), primary=used_primary)
    version = hashlib.sha256(json.dumps(inputs, sort_keys=True).encode()).hexdigest()[:16]
    pairs = [(camera, model, "camera_lidar") for camera in session.data["cameras"]
             for model in ("AT128", "QT128")
             if camera != active.get(model, {}).get("camera", "cam1") and camera in poses and model in poses]
    pairs += [(edge.split("_")[1], edge.split("_")[0], "camera_camera")
              for edge in (visual or {}).get("missing_edges", []) if poses]
    for target_device, source_device, category in pairs:
        name = f"{target_device}_{source_device}"
        target = base / "extrinsics/derived" / category / name / version / "extrinsics.json"
        value = dict(kind="derived_not_independent_measurement", target=target_device, source=source_device,
            camera_serials={c:session.data["cameras"][c] for c in (target_device,source_device)
                            if c in session.data["cameras"]},
            translation_unit="m", equation="p_target = T_target_from_source @ p_source",
            T_target_from_source=relative(poses,target_device,source_device).tolist(),
            inputs=inputs, qa_status="派生结果，继承输入限制；独立检查见validation目录")
        if not target.exists(): atomic_json(target,value)
        records.append(dict(category="extrinsics/derived/"+category, device=name,
            kind="derived_not_independent_measurement", file=str(target.relative_to(base)), inputs=inputs))
    # Keep discoverable records even when a newer intrinsic or active source
    # replaces their registration. No historical classified file is deleted.
    current_keys = {(r["file"], r["kind"]) for r in records}
    for key, record in previous_records.items():
        if key not in current_keys:
            records.append(dict(record, present_in_session=False))
    if catalog_signature(session.root) != signature:
        raise CatalogChangedError("参数或数据集在分类期间变化，正在重新更新分类目录")
    # Preserve old pointer/catalogue bytes before publishing a new current view.
    existing = [base / name for name in ("manifest.json", "extrinsics/derived/current.json")
                if (base / name).exists()]
    if existing:
        history = base / "history" / catalog_version
        history.mkdir(parents=True)
        for original in existing:
            shutil.copy2(original, history / original.name)
    manifest = dict(schema=1, session=str(session.root), catalog_version=catalog_version,
        generated_at=generated_at, source_snapshot=signature,
        camera_serials=session.data["cameras"], records=records,
        current_status=status, current_reason=reason,
        note="Categorized byte-identical parameter copies; immutable historical QA retained in qa_history and history/.")
    atomic_json(base / "extrinsics/derived/current.json", current)
    atomic_json(base / "manifest.json", manifest)
    return str(base)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--import-session", type=Path)
    group.add_argument("--catalog", type=Path)
    args = parser.parse_args()
    print(import_session(args.import_session) if args.import_session else refresh_parameter_catalog(args.catalog))
