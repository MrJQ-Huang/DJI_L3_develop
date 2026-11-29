"""Traceable exports and independent mechanical measurement records."""
from pathlib import Path
import shutil

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from .geometry import relative, mechanical_comparison
from .lidar_jobs import all_poses, profile_snapshot
from .laser_registry import effective_active, MODELS
from .dataset import locked
from .session import CAMERAS, atomic_json, read_json, digest, stamp


def active_sources(session):
    return {model: effective_active(session, "cam1", model) for model in MODELS
            if model in session.data.get("laser_active", {}) or model in session.data.get("laser", {})}


@locked
def compare(session, target, source, distance_mm, note, tolerance_mm, rpy=None, tolerance_deg=None,
            angle_mode="full", mounts=None):
    if source == target:
        raise ValueError("请选择两个不同设备")
    if not note.strip() or tolerance_mm <= 0:
        raise ValueError("请记录测量基准/工具及正的距离容差")
    result = mechanical_comparison(all_poses(session), target, source,
                                   distance_mm=distance_mm, rpy_deg=rpy if angle_mode == "full" else None,
                                   target_mount=mounts.get("target_mount") if mounts else None,
                                   source_mount=mounts.get("source_mount") if mounts else None)
    if rpy is not None and angle_mode != "full":
        index = {"roll": 0, "pitch": 1, "yaw": 2}[angle_mode]
        result["angle_difference_deg"] = float((result["rpy_xyz_deg"][index] - rpy[index] + 180) % 360 - 180)
    result.update(measured_distance_mm=distance_mm, reference_note=note,
                  tolerance_mm=tolerance_mm, measured_rpy_deg=rpy, tolerance_deg=tolerance_deg,
                  visual=session.data["visual"], primary_results={m: e["result"] for m, e in active_sources(session).items()},
                  created=stamp(), usage="independent_coarse_validation")
    result.update(angle_mode=angle_mode, mounts=mounts)
    result["distance_within_tolerance"] = abs(result["distance_difference_mm"]) <= tolerance_mm
    if rpy is not None:
        if tolerance_deg is None or tolerance_deg <= 0:
            raise ValueError("请填写正的角度容差")
        difference = result.get("rotation_difference_deg", abs(result.get("angle_difference_deg", 0)))
        result["rotation_within_tolerance"] = difference <= tolerance_deg
    session.data["measurements"].append(result)
    session.save()
    return result


@locked
def export_bundle(session):
    poses = all_poses(session)
    if not all(m in poses for m in ("AT128", "QT128")):
        raise ValueError("尚未得到两台雷达的当前版本主外参")
    folder = session.root / "exports" / stamp()
    folder.mkdir(parents=True)
    relative_transforms = {f"{a}_from_{b}": relative(poses, a, b).tolist()
                           for a in poses for b in poses if a != b}
    visual = session.data.get("visual") or {}
    visual_validation = {key: visual.get(key) for key in (
        "topology", "measured_edges", "missing_edges", "independent_cycles", "validation_scope")}
    result = dict(schema=1, root="cam1", translation_unit="m", equation="p_target = T_target_source @ p_source",
                  camera_serials=CAMERAS, camera_frames={c: f"{c}_optical_frame" for c in CAMERAS},
                  lidar=session.data["lidar"], root_from_device=poses, relative=relative_transforms,
                  qa_status="诊断参数·未通过独立验证" if any(e.get("diagnostic") for e in active_sources(session).values()) else "待人工验收", visual=session.data["visual"], visual_validation=visual_validation,
                  primary=active_sources(session), measurements=session.data["measurements"])
    atomic_json(folder / "transforms.json", result)
    (folder / "transforms.yaml").write_text(yaml.safe_dump(result, allow_unicode=True, sort_keys=False), encoding="utf-8")
    atomic_json(folder / "session.json", session.data)
    if visual.get("result"):
        shutil.copy2(session.resolve(visual["result"]), folder / "visual.json")
    if (session.root / "software.patch").exists():
        shutil.copy2(session.root / "software.patch", folder / "software.patch")
    for camera in CAMERAS:
        dest = folder / "intrinsics" / camera
        dest.mkdir(parents=True)
        original = session.intrinsic(camera)
        shutil.copy2(original, dest / "intrinsics.json")
        from calibration_system.integrated_calibration.camera.intrinsic_calibration import ros_yaml
        data = read_json(original)
        (dest / "camera_info.yaml").write_text(ros_yaml(camera, (data["image_width"], data["image_height"]),
            np.asarray(data["K"]), np.asarray(data["D"])), encoding="utf-8")
    for model, profile in session.data["lidar"].items():
        dest = folder / "lidar" / model
        dest.mkdir(parents=True)
        atomic_json(dest / "profile.json", profile_snapshot(profile))
        for key in ("correction", "firetimes"):
            if profile.get(key):
                shutil.copy2(profile[key], dest / (key + "_" + Path(profile[key]).name))
    (folder / "raw_edges").mkdir(exist_ok=True)
    for key, entry in session.data["stereo"].items():
        target = folder / "raw_edges" / (key + ".json")
        target.parent.mkdir(exist_ok=True)
        shutil.copy2(session.resolve(entry["result"]), target)
    for key, entry in active_sources(session).items():
        shutil.copy2(session.resolve(entry["result"]), folder / "raw_edges" / (key + ".json"))
    reports = folder / "reports"
    reports.mkdir()
    for i, record in enumerate(session.data["reports"]):
        source = session.resolve(record)
        shutil.copy2(source, reports / f"{i:04d}_{source.name}")
    nodes = []
    for device, pose in poses.items():
        if device == "cam1":
            continue
        child = f"{device}_optical_frame" if device in CAMERAS else session.data["lidar"][device]["frame"]
        p = np.asarray(pose)
        q = Rotation.from_matrix(p[:3, :3]).as_quat()
        args = ["--x", str(p[0, 3]), "--y", str(p[1, 3]), "--z", str(p[2, 3]),
                "--qx", str(q[0]), "--qy", str(q[1]), "--qz", str(q[2]), "--qw", str(q[3]),
                "--frame-id", "cam1_optical_frame", "--child-frame-id", child]
        nodes.append(f"        Node(package='tf2_ros', executable='static_transform_publisher', name='calibration_{device}', arguments={args!r}),")
    (folder / "static_tf.launch.py").write_text(
        "from launch import LaunchDescription\nfrom launch_ros.actions import Node\n\ndef generate_launch_description():\n    return LaunchDescription([\n" + "\n".join(nodes) + "\n    ])\n", encoding="utf-8")
    hashes = {str(p.relative_to(folder)): digest(p) for p in folder.rglob("*") if p.is_file()}
    atomic_json(folder / "manifest.sha256.json", hashes)
    return str(folder)
