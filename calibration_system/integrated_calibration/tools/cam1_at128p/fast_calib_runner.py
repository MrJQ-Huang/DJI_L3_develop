#!/usr/bin/python3
"""Run the vendored FAST-Calib core on paired ROS 2 camera/LiDAR scenes."""

import argparse
from datetime import datetime
import json
import re
import sqlite3
import subprocess
import sys
from pathlib import Path
if str(Path(__file__).resolve().parents[4]) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parents[4]))

import cv2
import numpy as np
import yaml
from calibration_system.integrated_calibration.lidar.board_detection import roi_mask
try:
    from .camera_identity import resolve_camera_identity
except ImportError:
    from camera_identity import resolve_camera_identity


HERE = Path(__file__).resolve().parent
DEFAULT_ADAPTER = HERE / "fast_calib_offline"
DEFAULT_INTRINSICS = (
    Path(__file__).resolve().parents[2]
    / "data/camera/cam1_parm_inside_DB2189859/calibration_20260918_111338/intrinsics.json"
)


def load_intrinsics(path):
    data = json.loads(path.read_text(encoding="utf-8"))
    matrix = np.asarray(data["K"], dtype=float).reshape(3, 3)
    distortion = np.asarray(data["D"], dtype=float).reshape(-1)
    if distortion.size < 4:
        raise RuntimeError("内参 D 至少需要 k1、k2、p1、p2 四项")
    return data, matrix, distortion


def scene_directories(session, bag_subdir="at128p", minimum=3):
    scenes = sorted(item for item in session.glob("scene_*") if item.is_dir())
    if len(scenes) < minimum:
        raise RuntimeError(f"{session} 中只有 {len(scenes)} 组 scene_*，当前任务至少需要 {minimum} 组")
    for scene in scenes:
        if not (scene / "image.png").is_file():
            raise RuntimeError(f"缺少相机原图：{scene / 'image.png'}")
        bags = list((scene / bag_subdir).glob("*.db3"))
        if len(bags) != 1:
            raise RuntimeError(f"{scene} 应包含且只包含一个 at128p/*.db3")
        report_path = scene / "capture_result.json"
        if report_path.is_file():
            report = json.loads(report_path.read_text(encoding="utf-8"))
            if report.get("status") != "CAPTURE_OK_NOT_CALIBRATED":
                raise RuntimeError(f"采集完整性检查未通过：{report_path}")
    return scenes


def roi_for_scene(scene, index, roi_source, margin):
    explicit = scene / "fast_calib_roi.json"
    if explicit.is_file():
        data = json.loads(explicit.read_text(encoding="utf-8"))
        keys = [f"{axis}_{bound}" for axis in "xyz" for bound in ("min", "max")]
        if not all(key in data for key in keys):
            raise RuntimeError(f"ROI 文件字段不完整：{explicit}")
        roi = {key: float(data[key]) for key in keys}
        if (not np.isfinite(list(roi.values())).all() or
                any(roi[f"{axis}_min"] >= roi[f"{axis}_max"] for axis in "xyz")):
            raise RuntimeError("板面范围无效，请重新提取或核对")
        if "plane_normal" in data:
            normal = np.asarray(data["plane_normal"], dtype=float)
            offset, tolerance = float(data["plane_offset"]), float(data["plane_tolerance_m"])
            if (normal.shape != (3,) or not np.isfinite(normal).all() or
                    not np.isclose(np.linalg.norm(normal), 1., atol=1e-4) or
                    not np.isfinite(offset) or not 0 < tolerance <= .2):
                raise RuntimeError("自动板面参数无效，请重新提取")
            roi.update(plane_normal=normal.tolist(), plane_offset=offset, plane_tolerance_m=tolerance)
        return roi, str(explicit)

    board = roi_source / f"{index:02d}" / "board.npz"
    if not board.is_file():
        raise RuntimeError(
            f"第 {index} 组缺少板面 ROI：既没有 {explicit}，也没有 {board}。"
            "请先用板面提取工具生成 calibration_results/NN/board.npz，"
            "或在场景目录保存 fast_calib_roi.json。")
    with np.load(board) as archive:
        xyz = np.asarray(archive["xyz"], dtype=float)
    if xyz.ndim != 2 or xyz.shape[1] != 3 or len(xyz) < 10:
        raise RuntimeError(f"板面点无效：{board}")
    low = xyz.min(axis=0) - margin
    high = xyz.max(axis=0) + margin
    values = {}
    for column, axis in enumerate("xyz"):
        values[f"{axis}_min"] = float(low[column])
        values[f"{axis}_max"] = float(high[column])
    return values, str(board)


def point_dtype(message):
    offsets = {field.name: field.offset for field in message.fields}
    missing = [name for name in ("x", "y", "z", "ring") if name not in offsets]
    if missing:
        raise RuntimeError(f"PointCloud2 缺少 FAST-Calib 所需字段：{', '.join(missing)}")
    expected = {"x": 7, "y": 7, "z": 7, "ring": 4}
    for field in message.fields:
        if field.name in expected and (field.datatype != expected[field.name] or field.count != 1):
            raise RuntimeError(f"PointCloud2字段类型不支持：{field.name}")
    return np.dtype({
        "names": ["x", "y", "z", "ring"],
        "formats": ["<f4", "<f4", "<f4", "<u2"],
        "offsets": [offsets[name] for name in ("x", "y", "z", "ring")],
        "itemsize": message.point_step,
    })


def bag_messages(database, expected_topic, *, strict_topic=False, nearest_unix_ns=None):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    uri = "file:" + str(database) + "?mode=ro"
    with sqlite3.connect(uri, uri=True) as connection:
        topics = connection.execute("SELECT id,name,type FROM topics").fetchall()
        matching = [row for row in topics if row[1] == expected_topic]
        if not matching and len(topics) == 1 and not strict_topic:
            matching = topics
            print(f"WARNING: 录包话题为 {topics[0][1]}，配置为 {expected_topic}；使用录包中的唯一话题", flush=True)
        if len(matching) != 1:
            names = ", ".join(row[1] for row in topics)
            raise RuntimeError(f"无法唯一确定点云话题 {expected_topic}；录包包含：{names}")
        topic_id, actual_name, message_type = matching[0]
        if message_type != "sensor_msgs/msg/PointCloud2":
            raise RuntimeError(f"{actual_name} 类型不是 sensor_msgs/msg/PointCloud2：{message_type}")
        if nearest_unix_ns is None:
            rows = connection.execute(
                "SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp", (topic_id,))
        else:
            rows = connection.execute(
                "SELECT data FROM messages WHERE topic_id=? ORDER BY ABS(timestamp - ?), timestamp LIMIT 1",
                (topic_id, int(nearest_unix_ns)))
        for (blob,) in rows:
            yield deserialize_message(blob, PointCloud2)


def order_frame_scanlines(points):
    """Order one frame's ring samples spatially, including azimuth wraparound."""
    if not len(points):
        return points
    angle = np.arctan2(points["y"], points["x"])
    order = np.lexsort((angle, points["ring"]))
    ordered_rings = points["ring"][order]
    boundaries = np.r_[0, np.flatnonzero(np.diff(ordered_rings)) + 1, len(order)]
    for low, high in zip(boundaries[:-1], boundaries[1:]):
        group = order[low:high]
        if len(group) < 2:
            continue
        angles = angle[group]
        gaps = np.r_[np.diff(angles), angles[0] + 2 * np.pi - angles[-1]]
        first = (int(np.argmax(gaps)) + 1) % len(group)
        order[low:high] = np.roll(group, -first)
    return points[order]


def export_pcd(scene, destination, roi, topic, bag_subdir="at128p", source_frame=None, *, sort_scanlines=False, boundary_destination=None, boundary_radius=.12, refine_boundary_plane=False):
    chunks = []
    boundaries = []
    database = next((scene / bag_subdir).glob("*.db3"))
    frame_count = 0
    for message in bag_messages(database, topic, strict_topic=bool(source_frame)):
        if source_frame and message.header.frame_id != source_frame:
            raise RuntimeError(f"点云frame不符：{message.header.frame_id} != {source_frame}")
        if message.height != 1 or message.is_bigendian:
            raise RuntimeError("当前离线适配器只支持小端、非组织 PointCloud2")
        data = np.frombuffer(message.data, dtype=point_dtype(message), count=message.width)
        xyz = np.column_stack([data[name] for name in ("x", "y", "z")])
        mask = roi_mask(xyz, roi)
        selected = np.empty(mask.sum(), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("ring", "<u2")])
        for name in selected.dtype.names:
            selected[name] = data[name][mask]
        if sort_scanlines or boundary_destination is not None:
            selected = order_frame_scanlines(selected)
        if boundary_destination is not None and not refine_boundary_plane:
            from calibration_system.integrated_calibration.lidar.qt_boundary import gap_boundaries
            boundaries.append(gap_boundaries(selected, roi, radius=boundary_radius))
        chunks.append(selected)
        frame_count += 1
    if not chunks:
        raise RuntimeError(f"录包没有点云消息：{database}")
    points = np.concatenate(chunks)
    if len(points) < 100:
        raise RuntimeError(f"ROI 内只有 {len(points)} 个点，请重新设置：{scene}")
    header = (
        "VERSION .7\nFIELDS x y z ring\nSIZE 4 4 4 2\nTYPE F F F U\n"
        f"COUNT 1 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(points)}\nDATA binary\n"
    )
    with destination.open("wb") as stream:
        stream.write(header.encode("ascii"))
        stream.write(points.tobytes())
    if boundary_destination is not None:
        from calibration_system.integrated_calibration.lidar.qt_boundary import write_edges
        if refine_boundary_plane:
            from calibration_system.integrated_calibration.lidar.qt_boundary import refined_plane, gap_boundaries
            refined = refined_plane(chunks, roi)
            boundaries = []
            for chunk in chunks:
                xyz = np.column_stack([chunk[name] for name in "xyz"])
                selected = chunk[roi_mask(xyz, refined)]
                boundaries.append(gap_boundaries(selected, refined, radius=boundary_radius))
            boundary_destination.with_suffix(".json").write_text(json.dumps(dict(
                method="confirmed_board_plane_refinement", roi=refined,
                source_roi=roi, radius_m=boundary_radius), indent=2))
        count = write_edges(boundary_destination, boundaries)
        if count < 20:
            raise RuntimeError(f"QT128本组可用孔边特征不足（{count}），请检查板面/遮挡和采样密度")
    return frame_count, len(points)


def write_opencv_yaml(path, values):
    path.write_text(
        "%YAML:1.0\n---\n" + "".join(f"{key}: {json.dumps(value)}\n" for key, value in values.items()),
        encoding="utf-8",
    )


def centers_from_record(path):
    text = path.read_text(encoding="utf-8")
    rows = []
    for prefix in ("lidar_centers:", "qr_centers:"):
        line = next((item for item in text.splitlines() if item.startswith(prefix)), None)
        if line is None:
            raise RuntimeError(f"FAST-Calib 中心记录缺少 {prefix}：{path}")
        centers = [[float(value) for value in item.split(",")]
                   for item in re.findall(r"\{([^}]+)\}", line)]
        if len(centers) != 4:
            raise RuntimeError(f"FAST-Calib 中心数量不是 4：{path}")
        rows.append(np.asarray(centers, dtype=float))
    return rows[0], rows[1]


def parse_transform(path):
    text = path.read_text(encoding="utf-8")
    rotation_match = re.search(r"Rcl:\s*\[([^]]+)", text)
    translation_match = re.search(r"Pcl:\s*\[([^]]+)", text)
    if not rotation_match or not translation_match:
        raise RuntimeError(f"不能解析 FAST-Calib 结果：{path}")
    rotation = np.array([float(value) for value in rotation_match.group(1).split(",")]).reshape(3, 3)
    translation = np.array([float(value) for value in translation_match.group(1).split(",")])
    if translation.size != 3:
        raise RuntimeError("FAST-Calib 输出的平移向量不是三维")
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=5e-4) or np.linalg.det(rotation) <= 0:
        raise RuntimeError("FAST-Calib 输出的旋转矩阵不合法")
    return rotation, translation


def metrics(record, rotation, translation, matrix, distortion):
    lidar, camera = centers_from_record(record)
    predicted = lidar @ rotation.T + translation
    error_3d = np.linalg.norm(predicted - camera, axis=1)
    projected = cv2.projectPoints(predicted, np.zeros(3), np.zeros(3), matrix, distortion)[0].reshape(-1, 2)
    reference = cv2.projectPoints(camera, np.zeros(3), np.zeros(3), matrix, distortion)[0].reshape(-1, 2)
    error_px = np.linalg.norm(projected - reference, axis=1)
    return {
        "rms_mm": float(np.sqrt(np.mean(error_3d ** 2)) * 1000),
        "max_mm": float(error_3d.max() * 1000),
        "rms_px": float(np.sqrt(np.mean(error_px ** 2))),
        "max_px": float(error_px.max()),
    }


def check_adapter(adapter):
    single = adapter / "build/official_single"
    multi = adapter / "build/official_multi"
    if not single.is_file() or not multi.is_file():
        raise RuntimeError(
            f"FAST-Calib 离线程序尚未编译。请先执行：bash {adapter / 'build.sh'}")
    return single, multi


def run_single(single, config, log_path, timeout, *, qt=False):
    with log_path.open("w", encoding="utf-8") as log:
        process = subprocess.run([str(single), str(config)], stdout=log,
                                 stderr=subprocess.STDOUT, timeout=timeout)
    log_text = log_path.read_text()
    if qt and "Using derived QT scan-gap boundary features:" not in log_text:
        raise RuntimeError("单场景程序未确认加载QT孔边特征，请重新构建FAST-Calib离线适配器并检查run.log")
    if qt and "LIDAR_PLANE_ALIGNMENT orthonormal" not in log_text:
        raise RuntimeError("单场景程序未确认QT板面对齐使用正交旋转，请重新构建FAST-Calib离线适配器")
    if qt and process.returncode == 0 and "LIDAR_SORT radial_upright" not in log_text:
        raise RuntimeError("单场景程序未确认QT环视孔序，请重新构建FAST-Calib离线适配器")
    return process


def run(args):
    session = args.session.expanduser().resolve()
    intrinsics = args.intrinsics.expanduser().resolve()
    adapter = args.adapter.expanduser().resolve()
    roi_source = (args.roi_source.expanduser().resolve() if args.roi_source
                  else session / "calibration_results")
    bag_subdir = getattr(args, "bag_subdir", "at128p")
    source_frame = getattr(args, "source_frame", None)
    if Path(bag_subdir).name != bag_subdir or bag_subdir in (".", ".."):
        raise RuntimeError("bag-subdir必须为单一目录名")
    manifest_path = getattr(args, "scene_manifest", None)
    fixed_transform = getattr(args, "fixed_transform", None)
    min_training_scenes = getattr(args, "min_training_scenes", 3)
    training_records = getattr(args, "training_records", "last3")
    minimum_scenes = 2 if fixed_transform else max(3, min_training_scenes)
    scene_roles = None
    if manifest_path:
        listed = json.loads(Path(manifest_path).read_text(encoding="utf-8"))
        scene_roles = [item["role"] for item in listed]
        if any(role not in ("train", "validation") for role in scene_roles):
            raise RuntimeError("场景角色无效")
        scenes = [Path(item["path"]).resolve() for item in listed]
        if len(scenes) != len(set(scenes)) or len(scenes) < minimum_scenes:
            raise RuntimeError(f"场景清单重复或不足{minimum_scenes}组")
        for scene in scenes:
            if not (scene / "image.png").is_file() or len(list((scene / bag_subdir).glob("*.db3"))) != 1:
                raise RuntimeError(f"场景原图或bag不完整：{scene}")
            if json.loads((scene / "capture_result.json").read_text())["status"] != "CAPTURE_OK_NOT_CALIBRATED":
                raise RuntimeError(f"场景采集检查未通过：{scene}")
    else:
        scenes = scene_directories(session, bag_subdir, minimum_scenes)
        if fixed_transform:
            scene_roles = ["validation"] * len(scenes)
    intrinsics_data, matrix, distortion = load_intrinsics(intrinsics)
    if source_frame and (distortion.size != 5 or abs(float(distortion[4])) > 1e-12):
        raise RuntimeError("当前FAST核心要求五项针孔畸变且k3=0")
    identity = resolve_camera_identity(
        scenes, intrinsics_data, getattr(args, "serial", None),
        getattr(args, "allow_legacy_identity", False))
    print(f"CAMERA {identity['camera_serial']} -> {identity['target_frame']}", flush=True)
    for note in identity["identity_notes"]:
        print("IDENTITY " + note, flush=True)
    expected_size = intrinsics_data.get("image_size")
    if expected_size is None and "image_width" in intrinsics_data and "image_height" in intrinsics_data:
        expected_size = [intrinsics_data["image_width"], intrinsics_data["image_height"]]
    if not expected_size:
        raise RuntimeError("内参缺少 image_size 或 image_width/image_height，无法核验采集分辨率")
    for scene in scenes:
        image = cv2.imread(str(scene / "image.png"))
        if image is None:
            raise RuntimeError(f"不能读取 {scene / 'image.png'}")
        if expected_size and list(expected_size) != [image.shape[1], image.shape[0]]:
            raise RuntimeError(f"{scene.name} 内参分辨率 {expected_size} 与图像 {image.shape[1]}x{image.shape[0]} 不一致")
    if scene_roles is None and not 0 <= args.holdout < len(scenes) - 2:
        raise RuntimeError("验证组数必须保证至少留下 3 个训练场景")

    rois = []
    for index, scene in enumerate(scenes, 1):
        roi, source = roi_for_scene(scene, index, roi_source, args.roi_margin)
        rois.append((roi, source))
        print(f"CHECK {index:02d} {scene.name} ROI={source}", flush=True)
    if args.dry_run:
        print(f"检查通过：{len(scenes)} 组，末 {args.holdout} 组保留验证", flush=True)
        return None

    single, multi = check_adapter(adapter)
    output = (args.output.expanduser().resolve() if args.output else
              session / "fast_calib_results" / ("calibration_" + datetime.now().strftime("%Y%m%d_%H%M%S")))
    output.mkdir(parents=True, exist_ok=False)
    topic = args.topic
    extra = {
        "fx": float(matrix[0, 0]), "fy": float(matrix[1, 1]),
        "cx": float(matrix[0, 2]), "cy": float(matrix[1, 2]),
        "k1": float(distortion[0]), "k2": float(distortion[1]),
        "p1": float(distortion[2]), "p2": float(distortion[3]),
        "marker_size": args.marker_size,
        "delta_width_qr_center": args.marker_center_width / 2.0,
        "delta_height_qr_center": args.marker_center_height / 2.0,
        "delta_width_circles": args.hole_center_width,
        "delta_height_circles": args.hole_center_height,
        "circle_radius": args.hole_diameter / 2.0,
        "min_detected_markers": 3,
    }
    manifest = []
    successful = []
    for index, (scene, (roi, roi_path)) in enumerate(zip(scenes, rois), 1):
        destination = output / f"{index:02d}"
        destination.mkdir()
        pcd = destination / "input.pcd"
        print(f"[{index}/{len(scenes)}] 导出 ROI 点云：{scene.name}", flush=True)
        sort_scanlines = getattr(args, "lidar_id", None) == "QT128"
        boundary_path = destination / "qt_boundary_features.pcd" if sort_scanlines else None
        frames, points = export_pcd(scene, pcd, roi, topic, bag_subdir, source_frame,
                                   sort_scanlines=sort_scanlines, boundary_destination=boundary_path,
                                   boundary_radius=args.hole_diameter / 2)
        params = {
            **extra, "image_path": str(scene / "image.png"), "bag_path": str(pcd),
            "lidar_topic": topic, "output_path": str(destination), **roi,
        }
        if boundary_path is not None:
            params["input_edge_cloud"] = str(boundary_path)
            params["lidar_sort_mode"] = "radial_upright"
            params["orthonormal_plane_alignment"] = 1
        config = destination / "params.yaml"
        write_opencv_yaml(config, params)
        log_path = destination / "run.log"
        process = run_single(single, config, log_path, args.timeout, qt=sort_scanlines)
        attempts = [dict(method="scan_gap_boundaries" if sort_scanlines else "original",
                         exit_code=process.returncode, config=config.name, log=log_path.name)]
        if (sort_scanlines and process.returncode == 3 and "plane_normal" in roi and
                re.search(r"^CENTER_COUNTS\s+4\s+0\s*$", log_path.read_text(), re.MULTILINE)):
            # Retry feature extraction only. No camera pose or fixed transform
            # is used to select the plane, the holes or the successful attempt.
            initial_log = destination / "run.initial.log"
            initial_log.write_bytes(log_path.read_bytes())
            attempts[0]["log"] = initial_log.name
            refined_boundary = destination / "qt_boundary_features_refined.pcd"
            try:
                export_pcd(scene, pcd, roi, topic, bag_subdir, source_frame,
                    sort_scanlines=True, boundary_destination=refined_boundary,
                    boundary_radius=args.hole_diameter / 2, refine_boundary_plane=True)
            except (ValueError, RuntimeError) as error:
                attempts.append(dict(method="refined_board_plane_20mm", error=str(error)))
                with log_path.open("a") as log:
                    log.write(f"\nQT备用板面提取未执行：{error}\n")
            else:
                refined_config = destination / "params_refined_plane.yaml"
                write_opencv_yaml(refined_config, dict(params, input_edge_cloud=str(refined_boundary)))
                process = run_single(single, refined_config, log_path, args.timeout, qt=True)
                attempts.append(dict(method="refined_board_plane_20mm", exit_code=process.returncode,
                                     config=refined_config.name, log=log_path.name))
        (destination / "exit_code.txt").write_text(str(process.returncode), encoding="ascii")
        ok = process.returncode == 0 and (destination / "circle_center_record.txt").is_file()
        if ok:
            successful.append(index)
        manifest.append({
            "index": index, "scene": scene.name, "frames": frames, "roi_points": points,
            "roi_source": roi_path, "roi": roi, "exit_code": process.returncode,
            "extraction_ok": ok, "extraction_attempts": attempts,
        })
        print(f"[{index}/{len(scenes)}] {'提取成功' if ok else '提取失败，详见 run.log'}", flush=True)

    held_out = ([i for i, role in enumerate(scene_roles, 1) if role == "validation"]
                if scene_roles is not None else
                (list(range(len(scenes) - args.holdout + 1, len(scenes) + 1)) if args.holdout else []))
    training = [index for index in successful if index not in held_out]
    if len(training) < max(3, min_training_scenes) and not fixed_transform:
        raise RuntimeError(f"训练组中只有 {len(training)} 组提取成功，至少需要 {max(3, min_training_scenes)} 组")
    use_all = training_records == "all"
    actually_used = [] if fixed_transform else (training if use_all else training[-3:])
    multi_dir = output / "multi"
    multi_dir.mkdir()
    combined = "".join((output / f"{index:02d}" / "circle_center_record.txt").read_text(encoding="utf-8")
                       for index in training)
    (multi_dir / "circle_center_record.txt").write_text(combined, encoding="utf-8")
    write_opencv_yaml(multi_dir / "params.yaml", {"output_path": str(multi_dir), "use_all_training_records": int(use_all)})
    if fixed_transform:
        fixed = np.asarray(json.loads(Path(fixed_transform).read_text()), dtype=float)
        if (fixed.shape != (4, 4) or not np.isfinite(fixed).all() or
                not np.allclose(fixed[3], [0, 0, 0, 1]) or
                not np.allclose(fixed[:3, :3].T @ fixed[:3, :3], np.eye(3), atol=5e-4) or
                np.linalg.det(fixed[:3, :3]) <= 0):
            raise RuntimeError("固定验证外参无效")
        rotation, translation = fixed[:3, :3], fixed[:3, 3]
    else:
        with (multi_dir / "run.log").open("w", encoding="utf-8") as log:
            subprocess.run([str(multi), str(multi_dir / "params.yaml")], stdout=log,
                           stderr=subprocess.STDOUT, check=True, timeout=args.timeout)
        rotation, translation = parse_transform(multi_dir / "multi_calib_result.txt")
        if use_all:
            acknowledgement = re.search(r"USED_TRAINING_BLOCKS\s+(\d+)", (multi_dir / "run.log").read_text())
            if acknowledgement is None or int(acknowledgement[1]) != len(actually_used):
                raise RuntimeError("多场景程序未确认使用全部训练组，请重新构建FAST-Calib离线适配器")
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation
    per_scene = []
    for index in successful:
        role = "validation" if index in held_out else ("used_by_official_multi" if index in actually_used else "training_not_used_by_official_multi")
        per_scene.append({"index": index, "role": role, **metrics(
            output / f"{index:02d}" / "circle_center_record.txt",
            rotation, translation, matrix, distortion)})
    result = {
        "status": "FIXED_TRANSFORM_VALIDATION" if fixed_transform else "FAST_CALIB_COMPLETED",
        "method": "HKU-MARS FAST-Calib official numerical core with ROS 2 offline adapter",
        "upstream_commit": "1018ecfdf9deda51b91a8a11bd11972a0b159008",
        "source_frame": source_frame or "at128p_lidar", **identity,
        "lidar_id": getattr(args, "lidar_id", None),
        "bag_subdir": bag_subdir,
        "lidar_point_order": "per_frame_ring_azimuth" if getattr(args, "lidar_id", None) == "QT128" else "decoder_order",
        "lidar_plane_alignment": "orthonormal" if getattr(args, "lidar_id", None) == "QT128" else "legacy",
        "equation": "p_camera = R @ p_lidar + t", "translation_unit": "m",
        "T_camera_from_lidar": transform.tolist(),
        "T_lidar_from_camera": np.linalg.inv(transform).tolist(),
        "intrinsics_path": str(intrinsics), "session_path": str(session),
        "successful_extraction": successful,
        "failed_extraction": [index for index in range(1, len(scenes) + 1) if index not in successful],
        "training_records": training, "actually_used_by_official_multi": actually_used,
        "training_selection": "fixed_transform_no_fit" if fixed_transform else training_records,
        "minimum_training_scenes": min_training_scenes,
        "local_adaptations": (["Opt-in all-training block selection; upstream weighted SVD fit unchanged."] if use_all and not fixed_transform else []) +
            (["QT128 per-frame ring/azimuth ordering, separate half-pitch scan-gap boundary features, residual duplicate-circle suppression, orthonormal plane alignment and radial upright hole ordering; optional failed-extraction retry refines the confirmed board with a 20mm slab. Recorded XYZ/ring data unchanged."] if getattr(args, "lidar_id", None) == "QT128" else []),
        "held_out": held_out, "per_scene_metrics": per_scene,
        "limits": [
            ("All successful training records are used by the locally extended multi-scene adapter."
             if use_all else "Official multi_scene.cpp uses only the final three training records."),
            "Held-out metrics exist only when FAST-Calib independently extracts that held-out scene.",
            "Residuals measure feature consistency and are not independent ground-truth extrinsic accuracy.",
            "Captures are static-scene paired recordings, not hardware-synchronized exposures.",
            "No TF or device configuration is changed automatically.",
        ],
        "scenes": manifest,
    }
    if getattr(args, "lidar_id", None) == "QT128":
        result["limits"].append("QT radial hole ordering assumes a roughly upright target and non-inverted camera image; half-pitch boundaries are derived estimates, not increased scanner resolution.")
    result_path = multi_dir / "extrinsics.json"
    result_path.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
    (multi_dir / "extrinsics.yaml").write_text(
        yaml.safe_dump(result, sort_keys=False, allow_unicode=True), encoding="utf-8")
    print("RESULT_JSON " + str(result_path), flush=True)
    return result_path


def parser():
    item = argparse.ArgumentParser(description=__doc__)
    item.add_argument("--session", type=Path, required=True, help="包含 scene_* 的采集会话目录")
    item.add_argument("--intrinsics", type=Path, default=DEFAULT_INTRINSICS)
    item.add_argument("--serial", help="预期相机序列号；省略时必须能由会话及内参元数据一致确定")
    item.add_argument("--allow-legacy-identity", action="store_true",
                      help="仅配合显式 --serial 人工确认缺失身份的历史数据，不允许覆盖已记录的身份冲突")
    item.add_argument("--roi-source", type=Path, help="含 NN/board.npz 的 calibration_results 目录")
    item.add_argument("--adapter", type=Path, default=DEFAULT_ADAPTER)
    item.add_argument("--output", type=Path, help="必须尚不存在；默认在会话下新建时间戳结果目录")
    item.add_argument("--topic", default="/at128p/lidar_points")
    item.add_argument("--bag-subdir", default="at128p")
    item.add_argument("--source-frame")
    item.add_argument("--lidar-id")
    item.add_argument("--scene-manifest", type=Path,
                      help="JSON list of explicit scene paths and train/validation roles")
    item.add_argument("--fixed-transform", type=Path,
                      help="Evaluate a fixed 4x4 metre transform; do not fit a new transform")
    item.add_argument("--training-records", choices=["last3", "all"], default="last3",
                      help="Legacy final-three selection or opt-in all-training adapter")
    item.add_argument("--min-training-scenes", type=int, default=3)
    item.add_argument("--holdout", type=int, default=2)
    item.add_argument("--roi-margin", type=float, default=0.12)
    item.add_argument("--marker-size", type=float, default=0.2)
    item.add_argument("--marker-center-width", type=float, default=1.1)
    item.add_argument("--marker-center-height", type=float, default=0.7)
    item.add_argument("--hole-center-width", type=float, default=0.5)
    item.add_argument("--hole-center-height", type=float, default=0.4)
    item.add_argument("--hole-diameter", type=float, default=0.24)
    item.add_argument("--timeout", type=float, default=240.0)
    item.add_argument("--dry-run", action="store_true", help="只检查输入、内参和各组 ROI")
    return item


def main():
    args = parser().parse_args()
    positive = [args.roi_margin, args.marker_size, args.marker_center_width,
                args.marker_center_height, args.hole_center_width,
                args.hole_center_height, args.hole_diameter, args.timeout]
    if any(value <= 0 for value in positive):
        raise RuntimeError("板参数、ROI 余量和超时必须为正数")
    if args.min_training_scenes < 3:
        raise RuntimeError("训练组下限不能少于3组")
    run(args)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (RuntimeError, OSError, ValueError, KeyError, sqlite3.Error, subprocess.SubprocessError) as error:
        print(f"ERROR: {error}", file=sys.stderr, flush=True)
        sys.exit(1)
