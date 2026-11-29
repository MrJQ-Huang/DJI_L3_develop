"""Static capture, explicit-source FAST jobs and fixed-transform projection."""
import argparse
import json
import os
import shutil
import uuid
from pathlib import Path
import signal
import subprocess
import sys
import time
from threading import Event, Lock, Thread

import cv2
import numpy as np

from calibration_system.integrated_calibration.camera.stereo_calibration import load_intrinsics
from calibration_system.integrated_calibration.lidar.devices import read_identity
from .geometry import transform, relative
from ..paths import RESOURCE_ROOT
from .session import Session, ROOT, CAMERAS, read_json, atomic_json, digest, stamp
from .vision import visual_result
from .laser_registry import locked_operation

MIN_LIDAR_TRAINING_SCENES = 6
MIN_LIDAR_TEST_SCENES = 2


class CaptureProgress:
    """One-Hz stdout telemetry; never accesses camera or ROS handles."""
    def __init__(self, camera, model, role, stats):
        self.camera, self.model, self.role, self.stats = camera, model, role, stats
        self.stage, self.image_captured = "waiting_cloud", False
        self.snapshot_input, self.request_nonce = None, None
        self.started = self.stage_started = time.monotonic()
        self._stop, self._lock = Event(), Lock()
        self._thread = Thread(target=self._heartbeat, name="calibration-capture-progress", daemon=True)

    def start(self):
        self.emit()
        self._thread.start()

    def emit(self, stage=None, *, image_captured=None, error=None, snapshot_input=None, request_nonce=None):
        with self._lock:
            now = time.monotonic()
            if stage is not None and stage != self.stage:
                self.stage, self.stage_started = stage, now
            if image_captured is not None:
                self.image_captured = bool(image_captured)
            payload = dict(stage=self.stage, camera=self.camera, model=self.model, role=self.role,
                           seconds=round(now-self.stage_started, 2), elapsed_s=round(now-self.started, 2),
                           frame_count=self.stats.get("count", 0), image_captured=self.image_captured)
            if snapshot_input is not None:
                self.snapshot_input = str(snapshot_input)
            if request_nonce is not None:
                self.request_nonce = request_nonce
            if self.snapshot_input:
                payload.update(snapshot_input=self.snapshot_input,request_nonce=self.request_nonce)
            if error:
                payload["error"] = str(error)
            print("AGPS_PROGRESS " + json.dumps(payload, ensure_ascii=False, allow_nan=False), flush=True)

    def _heartbeat(self):
        while not self._stop.wait(1.):
            self.emit()

    def close(self, *, complete, error=None):
        self._stop.set()
        if self._thread.ident is not None:
            self._thread.join(timeout=2.)
        self.emit("complete" if complete else "failed", error=error)


def validation_summary(result, expected_count):
    records = [r for r in result["per_scene_metrics"] if r["role"] == "validation"]
    held_out = result.get("held_out", [])
    indices = [r["index"] for r in records]
    return dict(validation_count=len(records),
        validation_accepted=expected_count >= MIN_LIDAR_TEST_SCENES and len(held_out) == expected_count and
        len(indices) == expected_count and len(set(indices)) == expected_count and set(indices) == set(held_out) and
        all(r["rms_mm"] <= 20 and r["rms_px"] <= 3 for r in records))


def profile_snapshot(profile):
    result = dict(profile)
    for key in ("correction", "firetimes"):
        if profile.get(key):
            result[key + "_sha256"] = digest(profile[key])
    return result


def edge_path(session, camera, model, role):
    return session.folder("laser", f"{camera}_{model}", role)


def save_capture_report(scene, report):
    atomic_json(scene / "capture_result.json", report)
    atomic_json(scene / "raw_files.sha256.json", {
        str(p.relative_to(scene)): digest(p) for p in scene.rglob("*")
        if p.is_file() and p.name not in ("raw_files.sha256.json", "selection.json")})
    if report["status"] != "CAPTURE_OK_NOT_CALIBRATED":
        # Selection is workflow metadata, not raw capture data. Preserve the
        # failed recording, but never let it enter a later solve implicitly.
        atomic_json(scene / "selection.json", dict(excluded=True,
            reason="采集未完成：" + (report.get("error") or "采集中断"),
            method="automatic_incomplete_capture", updated=stamp()))


def snapshot_input_directory(session, snapshot_input):
    """Constrain the mailbox to one direct, nonsymlink session-local child."""
    root = session.root.resolve() / ".capture_inputs"
    folder = Path(snapshot_input).absolute()
    if folder.parent != root or folder.name in (".", ".."):
        raise ValueError("实时图像输入必须是会话 .capture_inputs 下的直接子目录")
    if root.is_symlink() or folder.is_symlink():
        raise ValueError("实时图像输入不允许符号链接")
    if root.exists() and not root.is_dir() or folder.exists() and not folder.is_dir():
        raise ValueError("实时图像输入路径不是目录")
    root.mkdir(exist_ok=True)
    folder.mkdir(exist_ok=True)
    for name in ("request.json", "image.png", "image.json"):
        if (folder / name).is_symlink():
            raise ValueError("实时图像请求或响应不允许符号链接")
    return folder


def request_snapshot(session, snapshot_input, camera, model):
    folder = snapshot_input_directory(session, snapshot_input)
    if any((folder / name).exists() for name in ("request.json", "image.png", "image.json")):
        raise ValueError("实时图像输入已有请求或响应，请使用新的输入目录")
    request = dict(protocol="agps_live_snapshot_v1", request_nonce=uuid.uuid4().hex,
                   camera=camera, camera_serial=CAMERAS[camera], serial=CAMERAS[camera],
                   model=model, requested_unix_ns=time.time_ns())
    atomic_json(folder / "request.json", request)
    return request


def receive_snapshot(session, snapshot_input, request, scene, first_ns, last_ns, *, timeout=8.):
    """Copy a completed live-worker response; no SDK handle is opened here."""
    folder = snapshot_input_directory(session, snapshot_input)
    deadline = time.monotonic() + timeout
    while not (folder / "image.json").exists():
        if time.monotonic() >= deadline:
            raise ValueError("实时相机快照响应超时；原始点云已保留")
        time.sleep(.05)
    folder = snapshot_input_directory(session, snapshot_input)
    if read_json(folder / "request.json") != request:
        raise ValueError("实时图像请求在采集期间被修改")
    data = read_json(folder / "image.json")
    if not isinstance(data,dict) or data.get("request_nonce") != request["request_nonce"]:
        raise ValueError("实时图像响应 request_nonce 不匹配")
    if data.get("error"):
        raise ValueError("实时图像采集失败：" + str(data["error"]))
    if (data.get("camera_serial") != request["camera_serial"] or
            data.get("camera", request["camera"]) != request["camera"] or
            data.get("model",request["model"]) != request["model"]):
        raise ValueError("实时图像响应的设备身份不匹配")
    intrinsic = read_json(session.intrinsic(request["camera"],require_current=True))
    if data.get("camera_model") != intrinsic.get("camera_model"):
        raise ValueError("实时图像响应的相机型号不匹配")
    host_ns = data.get("frame_host_unix_ns")
    capture_ns = data.get("capture_unix_ns")
    if (isinstance(host_ns,bool) or not isinstance(host_ns,int) or isinstance(capture_ns,bool) or
            not isinstance(capture_ns,int) or capture_ns <= 0 or not first_ns <= host_ns <= last_ns or
            host_ns < request["requested_unix_ns"] - 1_000_000_000):
        raise ValueError("实时图像帧接收时间不在本次点云区间内，或帧已过期")
    frame = data.get("frame")
    if (not isinstance(frame,dict) or frame.get("lost_packets") != 0 or data.get("complete") is False or
            not isinstance(data.get("settings"),dict) or not isinstance(data.get("image_stats"),dict)):
        raise ValueError("实时图像不完整或缺少采集元信息")
    if not (folder / "image.png").is_file():
        raise ValueError("实时图像响应缺少PNG原图")
    temporary = Path(scene) / (".snapshot_" + uuid.uuid4().hex + ".png")
    try:
        shutil.copy2(folder / "image.png", temporary)
        if not data.get("image_sha256") or digest(temporary) != data["image_sha256"]:
            raise ValueError("实时图像PNG哈希不符或写入未完成")
        image = cv2.imread(str(temporary))
        expected = [intrinsic["image_width"],intrinsic["image_height"]]
        if (image is None or [image.shape[1],image.shape[0]] != expected or
                [frame.get("width"),frame.get("height")] != expected):
            raise ValueError("实时图像分辨率与内参不匹配")
        from calibration_system.integrated_calibration.tools.cam1_at128p.camera_identity import _check_capture_geometry
        _check_capture_geometry(folder,intrinsic)
        p99 = data["image_stats"].get("p99")
        if (isinstance(p99,bool) or not isinstance(p99,(int,float)) or not np.isfinite(p99) or
                p99 < 5 or np.percentile(image,99) < 5):
            raise ValueError("实时原图近乎全黑或统计无效，检查曝光和光圈")
        target = Path(scene) / "image.png"
        if target.exists() or target.with_suffix(".json").exists():
            raise ValueError("场景已有原图，不覆盖历史采集")
        os.replace(temporary,target)
        atomic_json(target.with_suffix(".json"),dict(data,snapshot_source="live_worker_mailbox"))
    finally:
        temporary.unlink(missing_ok=True)
    return data


@locked_operation
def capture(session, camera, model, role, snapshot_input=None):
    session.intrinsic(camera, require_current=True)
    mailbox = snapshot_input_directory(session,snapshot_input) if snapshot_input is not None else None
    import rclpy
    import rosbag2_py
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import PointCloud2
    from calibration_system.integrated_calibration.tools.cam1_at128p.fast_calib_runner import point_dtype
    from .laser_registry import pair_key
    pair_key(camera, model)
    profile = profile_snapshot(session.data["lidar"][model])
    identity = read_identity(model, profile)
    if profile.get("serial") != identity["serial"]:
        raise ValueError("请先在激光接入页自动读取并保存雷达设备信息")
    from .dataset import next_group_index
    from .names import lidar_scene_name
    index = next_group_index(session, "laser", f"{camera}_{model}", role)
    scene = edge_path(session, camera, model, role) / lidar_scene_name(camera,model,role,index)
    scene.mkdir()
    atomic_json(scene / "source.json", dict(model=model, profile=profile,
        visual=session.data.get("visual"), camera=camera, camera_serial=CAMERAS[camera], intrinsic=session.data["intrinsics"][camera], role=role,
        identity=identity))
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(scene / "pointcloud"), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    writer.create_topic(rosbag2_py.TopicMetadata(name=profile["topic"],
        type="sensor_msgs/msg/PointCloud2", serialization_format="cdr"))
    rclpy.init()
    node = rclpy.create_node("calibration_static_capture")
    stats = dict(count=0, first=None, last=None, error=None)
    def receive(message):
        try:
            if message.header.frame_id != profile["frame"]:
                raise ValueError("实际点云frame与会话不符")
            if message.height != 1 or message.is_bigendian:
                raise ValueError("不支持该点云布局")
            point_dtype(message)
            now = time.time_ns()
            writer.write(profile["topic"], serialize_message(message), now)
            stats["count"] += 1
            stats["first"] = stats["first"] or now
            stats["last"] = now
        except Exception as exc:
            stats["error"] = str(exc)
    subscription = node.create_subscription(PointCloud2, profile["topic"], receive, qos_profile_sensor_data)
    snapshot = None
    snapshot_request = None
    report = dict(status="INCOMPLETE", camera_serial=CAMERAS[camera], role=role,
                  lidar_id=model, source_frame=profile["frame"], hardware_synchronized=False)
    progress = CaptureProgress(camera, model, role, stats)
    progress.start()
    try:
        deadline = time.monotonic() + 15
        while not stats["count"]:
            rclpy.spin_once(node, timeout_sec=.1)
            if stats["error"] or time.monotonic() > deadline:
                raise ValueError(stats["error"] or "15秒未收到所选雷达点云；请启动本工作台对应驱动")
        started = time.monotonic()
        progress.emit("recording")
        while time.monotonic() - started < 10:
            rclpy.spin_once(node, timeout_sec=.05)
            if stats["error"]:
                raise ValueError(stats["error"])
            if snapshot is None and snapshot_request is None and time.monotonic() - started >= 2:
                if mailbox is not None:
                    snapshot_request = request_snapshot(session,mailbox,camera,model)
                    progress.emit("image_requested",snapshot_input=str(mailbox),request_nonce=snapshot_request["request_nonce"])
                else:
                    snapshot = subprocess.Popen([sys.executable, "-m", "calibration_system.integrated_calibration.camera.hikrobot_capture",
                        "snapshot", "--serial", CAMERAS[camera], "--output", str(scene / "image.png")], cwd=ROOT)
            if snapshot is not None and snapshot.poll() == 0 and not progress.image_captured:
                progress.emit(image_captured=True)
        if mailbox is not None:
            if snapshot_request is None:
                raise ValueError("未发出实时图像采集请求")
            receive_snapshot(session,mailbox,snapshot_request,scene,stats["first"],stats["last"])
        elif snapshot is None or snapshot.wait(timeout=8) != 0:
            raise ValueError("原图采集失败，可能被其他程序独占")
        progress.emit(image_captured=True)
        image = read_json(scene / "image.json")
        if image["camera_serial"] != CAMERAS[camera] or image["frame"]["lost_packets"]:
            raise ValueError("原图身份或完整性检查失败")
        if image["image_stats"]["p99"] < 5:
            raise ValueError("原图近乎全黑，检查曝光、光圈和镜头")
        frame_ns = image.get("frame_host_unix_ns",image["capture_unix_ns"])
        if not stats["first"] <= frame_ns <= stats["last"]:
            raise ValueError("图像不在点云记录区间内")
        if (stats["last"] - stats["first"]) < 9_000_000_000:
            raise ValueError("有效点云不足9秒")
        from calibration_system.integrated_calibration.tools.cam1_at128p.camera_identity import resolve_camera_identity
        resolve_camera_identity([scene], read_json(session.intrinsic(camera, require_current=True)), CAMERAS[camera])
        report.update(status="CAPTURE_OK_NOT_CALIBRATED", message_count=stats["count"],
                      duration_s=(stats["last"] - stats["first"]) / 1e9)
    except BaseException as exc:
        report["error"] = str(exc)
        raise
    finally:
        progress.emit("writing")
        try:
            if snapshot is not None and snapshot.poll() is None:
                snapshot.terminate()
                snapshot.wait(timeout=5)
            del writer
            node.destroy_node()
            rclpy.shutdown()
            save_capture_report(scene, report)
            from .dataset import touch_dataset
            touch_dataset(session, "laser", f"{camera}_{model}", role)
        except BaseException as exc:
            progress.close(complete=False, error=str(exc))
            raise
        else:
            progress.close(complete=report["status"] == "CAPTURE_OK_NOT_CALIBRATED", error=report.get("error"))
    print("SCENE " + str(scene), flush=True)
    return report


def scenes(session, camera, model, *, only_validation=False, require_roi=True, scene=None, verify_raw=True):
    roles = ["validation"] if only_validation else ["train", "validation"]
    selected = Path(scene).resolve() if scene is not None else None
    if selected is not None and (not selected.is_dir() or not selected.name.startswith("scene_") or
            selected.parent not in [session.root / "laser" / f"{camera}_{model}" / role for role in roles]):
        raise ValueError("请选择当前连接及角色下的已采集场景")
    profile = profile_snapshot(session.data["lidar"][model])
    result = []
    for role in roles:
        for path in sorted(edge_path(session, camera, model, role).glob("scene_*")):
            if selected is not None and path.resolve() != selected:
                continue
            selection = path / "selection.json"
            if selection.exists() and read_json(selection).get("excluded"):
                continue
            source = validate_scene_source(session, camera, model, path)
            if source.get("role") != role:
                raise ValueError("场景训练/验证角色被修改")
            if read_json(path / "capture_result.json")["status"] != "CAPTURE_OK_NOT_CALIBRATED":
                raise ValueError(f"场景采集未通过：{path.name}")
            if require_roi:
                roi = read_json(path / "fast_calib_roi.json")
                if not roi.get("reviewed"):
                    raise ValueError(f"场景板面尚未确认：{path.name}")
                from .roi_jobs import validate_confirmed
                validate_confirmed(session, camera, model, path, roi, verify_raw=verify_raw)
            else:
                from .roi_jobs import verify_scene_manifest
                verify_scene_manifest(path, verify_raw=verify_raw)
            result.append(dict(path=str(path), role=role))
    if selected is not None and not result:
        raise ValueError("所选场景已排除；请先核对采集状态，完整后再恢复")
    return result


def validate_scene_source(session, camera, model, scene):
    """Raw identity and local inputs; a visual graph is not a capture input."""
    from .laser_registry import pair_key
    pair_key(camera, model)
    scene = Path(scene).resolve()
    parents = [(session.root / "laser" / f"{camera}_{model}" / role).resolve()
               for role in ("train", "validation")]
    if scene.parent not in parents or not scene.name.startswith("scene_"):
        raise ValueError("场景不属于当前相机—雷达组合")
    source = read_json(scene / "source.json")
    if (source.get("model") != model or source.get("profile") != profile_snapshot(session.data["lidar"][model]) or
            source.get("intrinsic") != session.data["intrinsics"][camera] or
            source.get("camera", camera) != camera or source.get("camera_serial", CAMERAS[camera]) != CAMERAS[camera]):
        raise ValueError("场景设备或局部内参/雷达配置版本不符")
    # Legacy source.json has no camera fields; its image metadata remains the
    # authoritative serial check. Never infer identity from a directory alone.
    image_path = scene / "image.json"
    if image_path.exists() and read_json(image_path).get("camera_serial") != CAMERAS[camera]:
        raise ValueError("场景原图序列号不符")
    return source


def all_poses(session):
    from .laser_registry import effective_active
    poses = dict(visual_result(session)["poses"])
    for model in ("AT128", "QT128"):
        if model in session.data.get("laser_active", {}) or model in session.data.get("laser", {}):
            poses[model] = effective_active(session, "cam1", model)["T_camera_from_lidar"]
    return poses


@locked_operation
def solve(session, camera, model, validation=False, *, mode=None, version=None):
    """Solve a local candidate, validate that candidate, or check fixed active geometry."""
    from .laser_registry import (pair_key, candidate_transform, effective_active,
        register_candidate, record_validation, dataset_fingerprint)
    pair_key(camera, model)
    mode = mode or ("check" if validation else "solve")
    mode = "solve" if mode == "primary" else mode
    if mode not in ("solve", "candidate", "check"):
        raise ValueError("未知激光标定模式")
    validation = mode != "solve"
    session.intrinsic(camera, require_current=True)
    fixed_entry = (candidate_transform(session, camera, model, version, verify_raw=False) if mode == "candidate" else
                   effective_active(session, camera, model, verify_raw=False) if mode == "check" else None)
    listed = scenes(session, camera, model, only_validation=validation)
    training_count = sum(entry["role"] == "train" for entry in listed)
    test_count = sum(entry["role"] == "validation" for entry in listed)
    if validation and test_count < MIN_LIDAR_TEST_SCENES:
        raise ValueError(f"至少需要{MIN_LIDAR_TEST_SCENES}组已确认板面的独立测试场景；当前{test_count}组")
    if not validation and training_count < MIN_LIDAR_TRAINING_SCENES:
        raise ValueError(f"至少需要{MIN_LIDAR_TRAINING_SCENES}组有效训练场景；测试组不计入训练")
    dataset_before = dataset_fingerprint(session, camera, model)
    output = session.root / "runs" / f"{camera}_{model}" / stamp()
    output.parent.mkdir(parents=True, exist_ok=True)
    manifest = output.parent / (output.name + "_scenes.json")
    atomic_json(manifest, listed)
    profile = profile_snapshot(session.data["lidar"][model])
    intrinsic_before = session.data["intrinsics"][camera].copy()
    board_before = json.loads(json.dumps(session.data.get("board", {})))
    args = [sys.executable, str(RESOURCE_ROOT / "tools/cam1_at128p/fast_calib_runner.py"),
            "--session", str(output.parent), "--intrinsics", str(session.intrinsic(camera, require_current=True)),
            "--serial", CAMERAS[camera], "--bag-subdir", "pointcloud", "--scene-manifest", str(manifest),
            "--topic", profile["topic"], "--source-frame", profile["frame"], "--lidar-id", model,
            "--output", str(output)]
    board_arguments = {
        "--marker-size": board_before.get("marker_size_m", .2),
        "--marker-center-width": board_before.get("marker_center_m", [1.1, .7])[0],
        "--marker-center-height": board_before.get("marker_center_m", [1.1, .7])[1],
        "--hole-center-width": board_before.get("hole_center_m", [.5, .4])[0],
        "--hole-center-height": board_before.get("hole_center_m", [.5, .4])[1],
        "--hole-diameter": board_before.get("hole_diameter_m", .24)}
    for key, value in board_arguments.items():
        if not np.isfinite(value) or value <= 0:
            raise ValueError("标定板几何参数必须为有限正数")
        args.extend([key, str(value)])
    if validation:
        fixed = output.parent / (output.name + "_fixed.json")
        atomic_json(fixed, fixed_entry["T_camera_from_lidar"])
        args.extend(["--fixed-transform", str(fixed)])
    else:
        args.extend(["--training-records", "all", "--min-training-scenes", str(MIN_LIDAR_TRAINING_SCENES)])
    subprocess.run(args, cwd=ROOT, check=True)
    session.intrinsic(camera, require_current=True)
    if profile != profile_snapshot(session.data["lidar"][model]) or intrinsic_before != session.data["intrinsics"][camera] or board_before != session.data.get("board", {}):
        raise ValueError("任务期间设备或内参已变化，不登记结果")
    if dataset_before != dataset_fingerprint(session, camera, model):
        raise ValueError("任务期间数据集已变化，不登记结果")
    path = output / "multi/extrinsics.json"
    result = read_json(path)
    if (result["camera_serial"] != CAMERAS[camera] or result["source_frame"] != profile["frame"] or
            result["lidar_id"] != model or result["translation_unit"] != "m"):
        raise ValueError("求解结果设备、方向或单位不符")
    matrix = transform(result["T_camera_from_lidar"])
    if not validation and (len(result["actually_used_by_official_multi"]) < MIN_LIDAR_TRAINING_SCENES or
            result["actually_used_by_official_multi"] != result["training_records"] or
            result["training_records"] != [i for i, item in enumerate(listed, 1) if item["role"] == "train"] or
            result["held_out"] != [i for i, item in enumerate(listed, 1) if item["role"] == "validation"] or
            set(result["actually_used_by_official_multi"]) & set(result["held_out"])):
        raise ValueError("必须使用至少6组有效训练且全部参与求解，测试组不得参与")
    if result["held_out"] != [i for i, item in enumerate(listed, 1) if item["role"] == "validation"]:
        raise ValueError("求解结果测试组索引与输入清单不一致")
    if validation:
        if result.get("status") != "FIXED_TRANSFORM_VALIDATION":
            raise ValueError("固定验证未返回固定验证结果")
        if not np.allclose(matrix, fixed_entry["T_camera_from_lidar"], atol=1e-10, rtol=0):
            raise ValueError("固定验证返回了改变后的矩阵，拒绝登记")
        result["validation_inputs"] = dict(primary=fixed_entry["result"],
            visual=(fixed_entry.get("composition_inputs") or {}).get("visual"), camera=camera, profile=profile,
            scope=fixed_entry.get("scope", "local"), composition_inputs=fixed_entry.get("composition_inputs"),
            mode=mode, candidate_version=fixed_entry.get("version"),
            active_camera=fixed_entry.get("camera"), dataset=dataset_before,
            intrinsic=intrinsic_before)
        atomic_json(path, result)
    record = session.archive(path, f"laser/{camera}_{model}")
    summary = validation_summary(result, test_count)
    summary["validation_accepted"] = summary["validation_accepted"] and not result.get("failed_extraction")
    if validation:
        session.data["reports"].append(record)
        if mode == "candidate":
            record_validation(session, camera, model, fixed_entry["version"], record, summary)
    else:
        register_candidate(session, camera, model, record, profile=profile,
            qa_status="数值留出检查通过·待人工验收" if summary["validation_accepted"] else "待独立验证或验证未通过", training_count=len(result["actually_used_by_official_multi"]), **summary)
    session.save()
    return str(path)


def projection_images(image, xyz, t, k, d, roi=None):
    """Keep all returns visible, with a separate independently selected ROI view."""
    from calibration_system.integrated_calibration.lidar.board_detection import roi_mask
    xyz = np.asarray(xyz)
    t = transform(t)
    cp = xyz @ t[:3, :3].T + t[:3, 3]
    valid = np.flatnonzero(np.isfinite(cp).all(axis=1) & (cp[:, 2] > .1))
    pixels = (cv2.projectPoints(cp[valid], np.zeros(3), np.zeros(3), k, d)[0].reshape(-1, 2)
              if len(valid) else np.empty((0, 2)))
    inside = np.isfinite(pixels).all(axis=1) & (pixels[:, 0] >= 0) & (pixels[:, 0] < image.shape[1]) & (pixels[:, 1] >= 0) & (pixels[:, 1] < image.shape[0])
    px = pixels[inside].astype(int)
    overview = image.copy()
    overview[px[:, 1], px[:, 0]] = [0, 40, 240]
    images = dict(all_returns=overview)
    info = dict(projected_points=len(px), board_points=0, occlusion_resolved=False)
    if roi is not None:
        selected = roi_mask(xyz, roi)[valid[inside]]
        board_px = px[selected]
        info["board_points"] = len(board_px)
        board_image = image.copy()
        board_image[board_px[:, 1], board_px[:, 0]] = [50, 220, 50]
        overview[board_px[:, 1], board_px[:, 0]] = [50, 220, 50]
        images["board"] = board_image
        if len(board_px):
            low = np.maximum(board_px.min(axis=0) - 60, 0)
            high = np.minimum(board_px.max(axis=0) + 61, [image.shape[1], image.shape[0]])
            images["board_zoom"] = board_image[low[1]:high[1], low[0]:high[0]].copy()
            info["board_zoom_origin_px"] = low.tolist()
    return images, info


@locked_operation
def project(session, camera, model, scene, *, mode="active", version=None):
    from calibration_system.integrated_calibration.tools.cam1_at128p.fast_calib_runner import bag_messages, point_dtype
    from calibration_system.integrated_calibration.tools.cam1_at128p.camera_identity import resolve_camera_identity
    scene = Path(scene).resolve()
    if not scene.is_relative_to(session.root):
        raise ValueError("场景必须位于当前会话")
    source = validate_scene_source(session, camera, model, scene)
    # Projection verifies the same immutable raw manifest as solving.
    from .laser_registry import candidate_transform, effective_active
    from .roi_jobs import verify_scene_manifest
    verify_scene_manifest(scene, verify_raw=True)
    resolve_camera_identity([scene], read_json(session.intrinsic(camera, require_current=True)), CAMERAS[camera])
    if mode == "candidate":
        selected = candidate_transform(session, camera, model, version, verify_raw=False)
    elif mode in ("active", "check"):
        selected = effective_active(session, camera, model, verify_raw=False)
    else:
        raise ValueError("投影请选择candidate或active")
    t = transform(selected["T_camera_from_lidar"])
    data, k, d = load_intrinsics(session.intrinsic(camera, require_current=True))
    image = cv2.imread(str(scene / "image.png"))
    if image is None or [image.shape[1], image.shape[0]] != [data["image_width"], data["image_height"]]:
        raise ValueError("图像尺寸不匹配")
    bag = next((scene / "pointcloud").glob("*.db3"))
    image_metadata = read_json(scene / "image.json")
    capture_ns = image_metadata.get("frame_host_unix_ns",image_metadata.get("capture_unix_ns"))
    message = next(bag_messages(bag, session.data["lidar"][model]["topic"], strict_topic=True,
                                nearest_unix_ns=capture_ns))
    if message.header.frame_id != source["profile"]["frame"]:
        raise ValueError("点云frame不匹配")
    points = np.frombuffer(message.data, dtype=point_dtype(message), count=message.width)
    xyz = np.column_stack([points[n] for n in "xyz"])
    roi_path = scene / "fast_calib_roi.json"
    roi = read_json(roi_path) if roi_path.exists() else None
    if roi is not None:
        if not roi.get("reviewed"):
            raise ValueError("请先确认所选场景的激光板面，再生成板面投影")
        from .roi_jobs import validate_confirmed
        validate_confirmed(session, camera, model, scene, roi)
    images, display = projection_images(image, xyz, t, k, d, roi)
    output = session.root / "reports" / ("projection_" + stamp() + ".png")
    output.parent.mkdir(exist_ok=True)
    layers = {}
    for name, pixels in images.items():
        path = output if name == "all_returns" else output.with_name(output.stem + "_" + name + ".png")
        if not cv2.imwrite(str(path), pixels):
            raise ValueError("投影图写入失败")
        layers[name] = session.record(path)
    cloud_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
    report = output.with_suffix(".json")
    atomic_json(report, dict(kind="projection", camera=camera, model=model,
        source=session.record(scene / "source.json"), image=session.record(scene / "image.png"),
        database=session.record(bag), visual=(selected.get("composition_inputs") or {}).get("visual"),
        scope=selected.get("scope", "local"), composition_inputs=selected.get("composition_inputs"),
        primary=selected, parameter_mode=mode, T_camera_from_lidar=t.tolist(),
        projection=session.record(output), images=layers, display=display,
        board_roi=session.record(roi_path) if roi is not None else None,
        image_capture_unix_ns=capture_ns, cloud_header_unix_ns=cloud_ns,
        pointcloud_selection="nearest_bag_receive_time" if capture_ns is not None else "first_frame_legacy_no_image_time",
        host_arrival_delta_ms=(cloud_ns - capture_ns) / 1e6 if capture_ns is not None else None,
        display_note="全场景红点包含遮挡背景；绿色为已确认激光板面ROI。请结合board与board_zoom图检查，原始点及固定外参未调整。",
        hardware_synchronized=False))
    session.data["reports"].append(session.record(report))
    session.save()
    return str(output)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("operation", choices=["capture", "solve", "validate", "project", "roi", "activate"])
    parser.add_argument("--session", required=True)
    parser.add_argument("--camera", default="cam1", choices=list(CAMERAS))
    parser.add_argument("--model", default="AT128", choices=["AT128", "QT128"])
    parser.add_argument("--role", default="train", choices=["train", "validation"])
    parser.add_argument("--scene")
    parser.add_argument("--snapshot-input", type=Path)
    parser.add_argument("--validation-only", action="store_true")
    parser.add_argument("--mode", choices=["solve", "primary", "candidate", "check", "active"])
    parser.add_argument("--version")
    parser.add_argument("--validation", action="store_true")
    parser.add_argument("--allow-diagnostic", action="store_true")
    args = parser.parse_args()
    session = Session(args.session)
    if args.operation == "capture":
        result = capture(session, args.camera, args.model, args.role, snapshot_input=args.snapshot_input)
    elif args.operation == "activate":
        from .laser_registry import activate
        result = activate(session, args.camera, args.model, args.version, allow_diagnostic=args.allow_diagnostic)
    elif args.operation == "roi":
        from .roi_jobs import generate, validate_confirmed
        listed = scenes(session, args.camera, args.model, require_roi=False,
                        only_validation=args.validation_only, scene=args.scene, verify_raw=False)
        if not args.scene:
            pending = []
            for entry in listed:
                try:
                    roi = read_json(Path(entry["path"]) / "fast_calib_roi.json")
                    if not roi.get("reviewed"):
                        raise ValueError("未确认板面")
                    validate_confirmed(session, args.camera, args.model, Path(entry["path"]), roi)
                except (OSError, ValueError, KeyError, IndexError, TypeError):
                    pending.append(entry)
            listed = pending
        result = []
        for entry in listed:
            path = Path(entry["path"])
            if not args.scene:
                try:
                    from .roi_jobs import load_proposals
                    cached, _, _ = load_proposals(session, args.camera, args.model, path)
                    result.append(dict(scene=path.name, status=cached["status"], cached=True))
                    continue
                except (OSError, ValueError, KeyError):
                    pass
            result.append(generate(session, args.camera, args.model, path))
    elif args.operation == "project":
        result = project(session, args.camera, args.model, args.scene, mode=args.mode or "active", version=args.version)
    else:
        result = solve(session, args.camera, args.model, args.operation == "validate" or args.validation, mode=args.mode, version=args.version)
    print(json.dumps(result, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, KeyError) as exc:
        print(f"CHECK: {exc}", file=sys.stderr, flush=True)
        sys.exit(2)
