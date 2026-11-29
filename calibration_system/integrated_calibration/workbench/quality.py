"""Display recorded QA without treating registration or composition as acceptance."""
from .session import read_json


def reports(session):
    return [read_json(session.resolve(ref)) for ref in session.data["reports"]]


def visual_state(session, name, pair=False, history=None):
    if pair:
        entry = session.data["stereo"].get(name)
        kinds = ("stereo_validation", "graph_validation")
        expected = entry
    else:
        entry = session.data["intrinsics"].get(name)
        kinds = ("intrinsic_validation",)
        expected = {name: entry}
    if not entry:
        return "未实测·网络推导" if pair and name in (session.data.get("visual") or {}).get("missing_edges", []) else "待采集求解"
    from .dataset import result_dataset_current
    ref = entry["result"] if pair else entry
    try:
        if not result_dataset_current(session, ref):
            return "训练/验证数据已变化·需重新求解或验证"
    except (ValueError, OSError, KeyError):
        return "结果输入异常·需重新检查"
    for report in reversed(history if history is not None else reports(session)):
        if (report.get("kind") in kinds and report.get("camera", report.get("edge")) == name
                and report.get("inputs") == expected):
            try:
                from .dataset import effective_files, dataset_revision
                kind = "edges" if pair else "intrinsics"
                folder = session.root / kind / name / "validation"
                original = report.get("raw_files", [])
                current_paths = {str(p.relative_to(session.root)) for p in effective_files(session, folder)}
                if current_paths != {r["path"] for r in original}:
                    return "验证数据已变化·需重新验证"
                if report.get("validation_revision", 0) != dataset_revision(session, kind, name, "validation"):
                    return "验证数据已变化·需重新验证"
                for ref in original:
                    session.resolve(ref)
            except (ValueError, OSError, KeyError):
                return "验证数据已变化·需重新验证"
            state = "留出检查通过" if report["accepted"] else "留出检查未通过"
            if not pair and read_json(session.resolve(entry)).get("warnings"):
                state += "·覆盖警告"
            return state
    return "已求解·待独立验证"


def _legacy_local_report_current(session, report, active, selected):
    """Read-only legacy compatibility, limited to the original local camera."""
    from pathlib import Path
    import numpy as np
    from .session import digest
    from .dataset import dataset_revision
    from .lidar_jobs import profile_snapshot
    from .laser_registry import verify_legacy_inputs
    from .roi_jobs import validate_confirmed
    inputs = report["validation_inputs"]
    camera, model = inputs["camera"], report["lidar_id"]
    if (not active.get("legacy") or camera != active["camera"] or selected.get("scope") != "local" or
            inputs["primary"] != active["result"] or
            inputs.get("profile") != profile_snapshot(session.data["lidar"][model])):
        return False
    fit = read_json(session.resolve(active["result"]))
    training = fit.get("actually_used_by_official_multi", [])
    if not training or len(training) != len(set(training)) or set(training) & set(fit.get("held_out", [])):
        return False
    historical = (inputs.get("visual") or {}).get("intrinsics", {}).get(camera)
    current = session.data["intrinsics"][camera]
    if not historical or historical["sha256"] != current["sha256"]:
        return False
    session.resolve(historical)
    path = Path(report.get("intrinsics_path") or "")
    path = path if path.is_absolute() else session.root / path
    path = path.resolve()
    if (not report.get("intrinsics_path") or not path.is_relative_to(session.root.resolve()) or
            not path.is_file() or digest(path) != current["sha256"]):
        return False
    if (report.get("camera_serial") != selected["local_inputs"]["camera_serial"] or
            report.get("source_frame") != inputs["profile"]["frame"] or report.get("translation_unit") != "m" or
            not np.allclose(report["T_camera_from_lidar"], selected["T_camera_from_lidar"], atol=1e-10, rtol=0)):
        return False
    held = report.get("held_out", [])
    listed = report.get("scenes", [])
    indices = [item["index"] for item in listed]
    names = [item["scene"] for item in listed]
    metrics = [m["index"] for m in report.get("per_scene_metrics", []) if m.get("role") == "validation"]
    if (len(held) < 2 or len(set(held)) != len(held) or len(set(indices)) != len(indices) or
            len(set(names)) != len(names) or set(indices) != set(held) or
            len(set(metrics)) != len(metrics) or not set(metrics).issubset(set(held)) or
            report.get("training_records") or report.get("actually_used_by_official_multi")):
        return False
    key = f"{camera}_{model}"
    if (dataset_revision(session, "laser", key, "train") != inputs.get("training_revision", 0) or
            dataset_revision(session, "laser", key, "validation") != inputs.get("validation_revision", 0)):
        return False
    base = session.root / "laser" / key / "validation"
    actual = {p.name for p in base.glob("scene_*") if p.is_dir() and not (
        (p / "selection.json").exists() and read_json(p / "selection.json").get("excluded"))}
    if actual != set(names):
        return False
    verify_legacy_inputs(session, camera, model, report, verify_raw=False)
    for item in listed:
        scene = base / item["scene"]
        if read_json(scene / "capture_result.json").get("status") != "CAPTURE_OK_NOT_CALIBRATED":
            return False
        roi = read_json(scene / "fast_calib_roi.json")
        if not roi.get("reviewed") or roi.get("method") != "automatic_board_proposal":
            return False
        validate_confirmed(session, camera, model, scene, roi)
        if any(roi.get(k) != v for k, v in item.get("roi", {}).items()):
            return False
    return True


def laser_states(session, history=None):
    rows = []
    from .laser_registry import active_entry, qa
    for key, edge in session.data.get("laser_edges", {}).items():
        camera, model = key.split("_", 1)
        for entry in edge.get("versions", [])[-1:]:
            state = qa(session, camera, model, entry["version"])
            label = {"stale": "数据集/输入已变化", "validated": "数值检查通过·候选未激活",
                     "pending_or_failed": "候选待验证或未通过"}.get(state["status"], "待求解")
            try:
                active = active_entry(session, model)
                if active["result"] == entry["result"]:
                    label = label.replace("候选未激活", "当前已激活")
                    if active.get("diagnostic"):
                        label += "·诊断激活"
            except ValueError:
                pass
            rows.append((f"{camera}–{model}候选", label, state.get("reason", entry["version"])))
    for report in history if history is not None else reports(session):
        if report.get("status") != "FIXED_TRANSFORM_VALIDATION":
            continue
        inputs = report["validation_inputs"]
        camera, model = inputs["camera"], report["lidar_id"]
        try:
            if inputs.get("mode") == "candidate":
                from .laser_registry import get_candidate, dataset_fingerprint
                candidate = get_candidate(session, camera, model, inputs.get("candidate_version"))
                current = (candidate["result"] == inputs["primary"] and
                           inputs.get("dataset") == dataset_fingerprint(session, camera, model) and
                           qa(session, camera, model, candidate["version"])["status"] != "stale")
            else:
                active = active_entry(session, model)
                current = (inputs["primary"] == active["result"] and inputs["visual"] == session.data.get("visual"))
                if hasattr(session, "root"):
                    from .laser_registry import effective_active, dataset_fingerprint
                    selected = effective_active(session, camera, model)
                    if (not inputs.get("scope") and active.get("legacy") and
                            camera == active["camera"]):
                        current = _legacy_local_report_current(session, report, active, selected)
                    if inputs.get("scope") == "local" and selected.get("scope") == "local":
                        from .lidar_jobs import profile_snapshot
                        current = (inputs["primary"] == active["result"] and
                            inputs.get("intrinsic") == session.data["intrinsics"].get(camera) and
                            inputs.get("profile") == profile_snapshot(session.data["lidar"][model]))
                    if inputs.get("dataset"):
                        current = current and inputs["dataset"] == dataset_fingerprint(session, camera, model)
        except (ValueError, KeyError, OSError, TypeError):
            current = False
        metrics = report["per_scene_metrics"]
        from .lidar_jobs import validation_summary
        expected = len(report.get("held_out", []))
        try:
            accepted = validation_summary(report, expected)["validation_accepted"] and not report.get("failed_extraction")
        except (ValueError, KeyError, TypeError):
            accepted = False
        rows.append((f"{camera}–{model}", "历史版本" if not current else
                     "数值检查通过·待人工验收" if accepted else "验证未通过",
                     " / ".join(f"{m['rms_mm']:.2f} mm, {m['rms_px']:.2f} px" for m in metrics)))
    latest = {}
    for row in rows:
        latest[row[0]] = row
    return list(latest.values())
