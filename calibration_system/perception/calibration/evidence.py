"""Read-only evidence rules matching the integrated workbench's QA semantics.

No workbench imports: these helpers neither migrate sessions nor acquire devices.
"""
import hashlib
import json
from pathlib import Path

import numpy as np


def signature(path):
    try:
        stat = Path(path).stat()
        return [stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns]
    except FileNotFoundError:
        return None


def watch(path, provenance):
    provenance.setdefault("dependency_signatures", {})[str(path)] = signature(path)


def read_optional(path, provenance):
    watch(path, provenance)
    data = json.loads(path.read_text()) if path.exists() else {}
    if not isinstance(data, dict):
        raise ValueError("invalid_dataset_registry")
    return data


def result_current(ref, kind, device, revisions, bindings):
    revision = revisions.get(f"{kind}/{device}/train", 0)
    bound = bindings.get(ref.get("sha256"))
    if bound is None:
        return revision == 0
    return (bound.get("kind") == kind and bound.get("device") == device
            and bound.get("training_revision") == revision)


def visual_holdout_valid(report, kind, current_revision):
    intrinsic = kind == "intrinsic_validation"
    records = report.get("records", [])
    count = len(records)
    if (report.get("accepted") is not True or count < (4 if intrinsic else 2)
            or report.get("count") != count or report.get("skipped")
            or report.get("validation_revision", 0) != current_revision):
        return False
    identities = [r.get("image" if intrinsic else "pair_id") for r in records]
    if any(i is None for i in identities) or len(set(identities)) != count:
        return False
    values = np.asarray([r.get("rms_px", np.nan) for r in records], float)
    mean, maximum = report.get("mean_rms_px", np.nan), report.get("max_rms_px", np.nan)
    return bool(np.isfinite(values).all() and np.all(values >= 0)
                and np.isfinite([mean, maximum]).all()
                and np.isclose(mean, values.mean()) and np.isclose(maximum, values.max())
                and mean <= (.5 if intrinsic else 1.) and maximum <= 2.)


def lidar_holdout_valid(report):
    metrics = [m for m in report.get("per_scene_metrics", []) if m.get("role") == "validation"]
    held = report.get("held_out", [])
    indices = [m.get("index") for m in metrics]
    if (report.get("status") != "FIXED_TRANSFORM_VALIDATION" or report.get("failed_extraction")
            or len(held) < 2 or len(indices) != len(held)
            or any(type(i) is not int for i in held + indices)
            or len(set(held)) != len(held) or len(set(indices)) != len(indices) or set(indices) != set(held)):
        return False
    values = np.asarray([[m.get("rms_mm", np.nan), m.get("rms_px", np.nan)] for m in metrics], float)
    return bool(np.isfinite(values).all() and np.all(values >= 0)
                and np.all(values[:, 0] <= 20.) and np.all(values[:, 1] <= 3.))


def verify_profile(profile, registered, provenance):
    # Path changes are configuration changes, even when the old artifact exists.
    expected = {k: v for k, v in registered.items() if not k.endswith("_sha256")}
    actual = {k: v for k, v in profile.items() if not k.endswith("_sha256")}
    if actual != expected:
        raise ValueError("lidar_profile_changed")
    if not profile.get("correction"):
        raise ValueError("lidar_correction_missing")
    repo = Path(__file__).resolve().parents[3]
    for name in ("correction", "firetimes"):
        value = profile.get(name)
        if not value:
            continue
        path = Path(value)
        if not path.is_absolute():
            raise ValueError("lidar_device_path_not_absolute")
        # Known /workspace bind alias only; never guess by filename/serial.
        if not path.is_file() and path.is_relative_to("/workspace"):
            path = repo / path.relative_to("/workspace")
        expected_hash = registered.get(name + "_sha256")
        if not expected_hash or hashlib.sha256(path.read_bytes()).hexdigest() != expected_hash:
            raise ValueError("lidar_" + name + "_fingerprint_mismatch")
        watch(path, provenance)


def dataset_fingerprint(root, pair, revisions, roles, provenance):
    values = {"dataset_revisions": {role: revisions.get(f"laser/{pair}/{role}", 0) for role in roles}}
    for role in roles:
        for scene in sorted((root / "laser" / pair / role).glob("scene_*")):
            if not scene.is_dir():
                continue
            files = {}
            for name in ("source.json", "raw_files.sha256.json", "capture_result.json", "selection.json", "fast_calib_roi.json"):
                path = scene / name
                watch(path, provenance)
                files[name] = hashlib.sha256(path.read_bytes()).hexdigest() if path.exists() else None
            manifest = scene / "raw_files.sha256.json"
            selection = scene / "selection.json"
            excluded = selection.exists() and json.loads(selection.read_text()).get("excluded")
            stats = {}
            if manifest.exists() and not excluded:
                for name in json.loads(manifest.read_text()):
                    path = (scene / name).resolve()
                    if not path.is_relative_to(scene.resolve()) or not path.is_file():
                        raise ValueError("laser_raw_file_missing_or_outside_scene")
                    info = path.stat()
                    watch(path, provenance)
                    stats[name] = [info.st_size, info.st_mtime_ns]
            files["raw_stat"] = stats
            values[f"{role}/{scene.name}"] = files
    return hashlib.sha256(json.dumps(values, sort_keys=True).encode()).hexdigest()


def verify_legacy_training(root, camera, lid, result, intrinsic_ref, profile, board, read_ref, provenance):
    """Prove still-selected historical inputs when no revision snapshot exists.

    Like the workbench's verify_raw=False path, raw payload files are checked
    for presence/stat changes; source/manifest/ROI approvals are digest checked.
    """
    listed = result.get("scenes", [])
    used = result.get("actually_used_by_official_multi", [])
    ids = [item.get("index") for item in listed]
    if len(used) < 6 or len(set(used)) != len(used) or len(set(ids)) != len(ids) or not set(used).issubset(ids):
        raise ValueError("legacy_training_revision_unproven")
    for item in listed:
        if item["index"] not in used:
            continue
        name = item.get("scene", "")
        if not name or name in (".", "..") or "/" in name or "\\" in name:
            raise ValueError("legacy_scene_name_invalid")
        scene = root / "laser" / f"{camera}_{lid}" / "train" / name
        selection = read_optional(scene / "selection.json", provenance)
        if selection.get("excluded"):
            raise ValueError("legacy_training_scene_excluded")
        roi = read_optional(scene / "fast_calib_roi.json", provenance)
        if not roi.get("reviewed") or roi.get("method") != "automatic_board_proposal":
            raise ValueError("legacy_training_roi_unapproved")
        if any(roi.get(k) != v for k, v in item.get("roi", {}).items()):
            raise ValueError("legacy_training_roi_changed")
        approved = read_ref(roi["proposal"])["inputs"]
        if approved.get("board") != board or approved.get("intrinsic", {}).get("sha256") != intrinsic_ref["sha256"]:
            raise ValueError("legacy_training_geometry_changed")
        if ((root / approved["source"]["path"]).resolve() != (scene / "source.json").resolve()
                or (root / approved["raw_manifest"]["path"]).resolve() != (scene / "raw_files.sha256.json").resolve()):
            raise ValueError("legacy_training_approval_scene_mismatch")
        source = read_ref(approved["source"])
        raw_manifest = read_ref(approved["raw_manifest"])
        if source.get("intrinsic", {}).get("sha256") != intrinsic_ref["sha256"]:
            raise ValueError("legacy_training_intrinsic_changed")
        if any(source.get("profile", {}).get(k) != profile.get(k) for k in
               ("serial", "frame", "device_ip", "topic", "correction_sha256", "firetimes_sha256")):
            raise ValueError("legacy_training_device_changed")
        for relative, expected in raw_manifest.items():
            path = (scene / relative).resolve()
            if not path.is_relative_to(scene.resolve()) or not path.is_file():
                raise ValueError("legacy_training_raw_missing")
            watch(path, provenance)
            if path.suffix == ".json":
                value = read_ref({"path": str(path.relative_to(root)), "sha256": expected})
                if path.name == "capture_result.json" and value.get("status") != "CAPTURE_OK_NOT_CALIBRATED":
                    raise ValueError("legacy_training_capture_incomplete")
                if path.name == "image.json" and value.get("camera_serial") != result.get("camera_serial"):
                    raise ValueError("legacy_training_camera_changed")
