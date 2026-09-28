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

import cv2
import numpy as np
import yaml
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


def scene_directories(session):
    scenes = sorted(item for item in session.glob("scene_*") if item.is_dir())
    if len(scenes) < 3:
        raise RuntimeError(f"{session} 中只有 {len(scenes)} 组 scene_*，FAST-Calib 至少需要 3 组")
    for scene in scenes:
        if not (scene / "image.png").is_file():
            raise RuntimeError(f"缺少相机原图：{scene / 'image.png'}")
        bags = list((scene / "at128p").glob("*.db3"))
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
        return {key: float(data[key]) for key in keys}, str(explicit)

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
    return np.dtype({
        "names": ["x", "y", "z", "ring"],
        "formats": ["<f4", "<f4", "<f4", "<u2"],
        "offsets": [offsets[name] for name in ("x", "y", "z", "ring")],
        "itemsize": message.point_step,
    })


def bag_messages(database, expected_topic):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    uri = "file:" + str(database) + "?mode=ro"
    with sqlite3.connect(uri, uri=True) as connection:
        topics = connection.execute("SELECT id,name,type FROM topics").fetchall()
        matching = [row for row in topics if row[1] == expected_topic]
        if not matching and len(topics) == 1:
            matching = topics
            print(f"WARNING: 录包话题为 {topics[0][1]}，配置为 {expected_topic}；使用录包中的唯一话题", flush=True)
        if len(matching) != 1:
            names = ", ".join(row[1] for row in topics)
            raise RuntimeError(f"无法唯一确定点云话题 {expected_topic}；录包包含：{names}")
        topic_id, actual_name, message_type = matching[0]
        if message_type != "sensor_msgs/msg/PointCloud2":
            raise RuntimeError(f"{actual_name} 类型不是 sensor_msgs/msg/PointCloud2：{message_type}")
        rows = connection.execute(
            "SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp", (topic_id,))
        for (blob,) in rows:
            yield deserialize_message(blob, PointCloud2)


def export_pcd(scene, destination, roi, topic):
    chunks = []
    low = np.array([roi[f"{axis}_min"] for axis in "xyz"])
    high = np.array([roi[f"{axis}_max"] for axis in "xyz"])
    database = next((scene / "at128p").glob("*.db3"))
    frame_count = 0
    for message in bag_messages(database, topic):
        if message.height != 1 or message.is_bigendian:
            raise RuntimeError("当前离线适配器只支持小端、非组织 PointCloud2")
        data = np.frombuffer(message.data, dtype=point_dtype(message), count=message.width)
        xyz = np.column_stack([data[name] for name in ("x", "y", "z")])
        mask = np.isfinite(xyz).all(axis=1) & (xyz >= low).all(axis=1) & (xyz <= high).all(axis=1)
        selected = np.empty(mask.sum(), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("ring", "<u2")])
        for name in selected.dtype.names:
            selected[name] = data[name][mask]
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


def run(args):
    session = args.session.expanduser().resolve()
    intrinsics = args.intrinsics.expanduser().resolve()
    adapter = args.adapter.expanduser().resolve()
    roi_source = (args.roi_source.expanduser().resolve() if args.roi_source
                  else session / "calibration_results")
    scenes = scene_directories(session)
    intrinsics_data, matrix, distortion = load_intrinsics(intrinsics)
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
    if not 0 <= args.holdout < len(scenes) - 2:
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
        frames, points = export_pcd(scene, pcd, roi, topic)
        params = {
            **extra, "image_path": str(scene / "image.png"), "bag_path": str(pcd),
            "lidar_topic": topic, "output_path": str(destination), **roi,
        }
        config = destination / "params.yaml"
        write_opencv_yaml(config, params)
        with (destination / "run.log").open("w", encoding="utf-8") as log:
            process = subprocess.run([str(single), str(config)], stdout=log,
                                     stderr=subprocess.STDOUT, timeout=args.timeout)
        (destination / "exit_code.txt").write_text(str(process.returncode), encoding="ascii")
        ok = process.returncode == 0 and (destination / "circle_center_record.txt").is_file()
        if ok:
            successful.append(index)
        manifest.append({
            "index": index, "scene": scene.name, "frames": frames, "roi_points": points,
            "roi_source": roi_path, "roi": roi, "exit_code": process.returncode,
            "extraction_ok": ok,
        })
        print(f"[{index}/{len(scenes)}] {'提取成功' if ok else '提取失败，详见 run.log'}", flush=True)

    held_out = list(range(len(scenes) - args.holdout + 1, len(scenes) + 1)) if args.holdout else []
    training = [index for index in successful if index not in held_out]
    if len(training) < 3:
        raise RuntimeError(f"训练组中只有 {len(training)} 组提取成功，至少需要 3 组")
    actually_used = training[-3:]
    multi_dir = output / "multi"
    multi_dir.mkdir()
    combined = "".join((output / f"{index:02d}" / "circle_center_record.txt").read_text(encoding="utf-8")
                       for index in training)
    (multi_dir / "circle_center_record.txt").write_text(combined, encoding="utf-8")
    write_opencv_yaml(multi_dir / "params.yaml", {"output_path": str(multi_dir)})
    with (multi_dir / "run.log").open("w", encoding="utf-8") as log:
        subprocess.run([str(multi), str(multi_dir / "params.yaml")], stdout=log,
                       stderr=subprocess.STDOUT, check=True, timeout=args.timeout)
    rotation, translation = parse_transform(multi_dir / "multi_calib_result.txt")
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
        "status": "FAST_CALIB_COMPLETED",
        "method": "HKU-MARS FAST-Calib official numerical core with ROS 2 offline adapter",
        "upstream_commit": "1018ecfdf9deda51b91a8a11bd11972a0b159008",
        "source_frame": "at128p_lidar", **identity,
        "equation": "p_camera = R @ p_lidar + t", "translation_unit": "m",
        "T_camera_from_lidar": transform.tolist(),
        "T_lidar_from_camera": np.linalg.inv(transform).tolist(),
        "intrinsics_path": str(intrinsics), "session_path": str(session),
        "successful_extraction": successful,
        "failed_extraction": [index for index in range(1, len(scenes) + 1) if index not in successful],
        "training_records": training, "actually_used_by_official_multi": actually_used,
        "held_out": held_out, "per_scene_metrics": per_scene,
        "limits": [
            "Official multi_scene.cpp uses only the final three training records.",
            "Held-out metrics exist only when FAST-Calib independently extracts that held-out scene.",
            "Residuals measure feature consistency and are not independent ground-truth extrinsic accuracy.",
            "Captures are static-scene paired recordings, not hardware-synchronized exposures.",
            "No TF or device configuration is changed automatically.",
        ],
        "scenes": manifest,
    }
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
    item.add_argument("--holdout", type=int, default=6)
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
    run(args)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (RuntimeError, OSError, ValueError, KeyError, sqlite3.Error, subprocess.SubprocessError) as error:
        print(f"ERROR: {error}", file=sys.stderr, flush=True)
        sys.exit(1)
