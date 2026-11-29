"""Offline CLI and worker entry point (no GUI, ROS or implicit downloads).

python -m calibration_system.perception.cli image input.jpg --model /weights/yolo.pt --output out
python -m calibration_system.perception.cli video input.mp4 --model /weights/yolo.pt --font /fonts/cjk.ttc
python -m calibration_system.perception.cli worker --runtime-dir data/perception/runtime
python -m calibration_system.perception.cli worker --fusion --calibration-session /host/session --lidar-runtime-dir /host/runtime/clouds
python -m calibration_system.perception.cli pairs --session /host/session --pairs paired.jsonl --output paired-output
python -m calibration_system.perception.cli selftest [--infer --model /weights/yolo.pt]

Images: original.<ext>, annotated.png, result.json.
Videos: original.<ext>, annotated.mp4, annotated.png (first frame), results.json.
Pairs: results.jsonl, summary.json, per-frame original/annotated.png/result.json.
JSON video results are streamed to a temporary file, so RAM does not grow with
video length. Outputs use a new/empty directory to avoid replacing user data.
"""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile
import time
import uuid

from .backends import load_backend
from .runtime.exchange import LatestFrameExchange, atomic_bytes, atomic_json, validate_detections
from .runtime.worker import Worker, make_result


def load_config(path=None):
    default = Path(__file__).parent / "configs" / "default.json"
    with default.open(encoding="utf-8") as source:
        config = json.load(source)
    if path:
        with Path(path).open(encoding="utf-8") as source:
            override = json.load(source)
        if not isinstance(override, dict):
            raise ValueError("Configuration must be a JSON object")
        config.update(override)
    return config


def _write_image(path, image):
    import cv2
    ok, encoded = cv2.imencode(".png", image)
    if not ok:
        raise ValueError("Cannot encode annotated image")
    atomic_bytes(path, encoded.tobytes())


def _infer(backend, image, source, index, generation, camera, *, tracking_timestamp=None):
    start = time.monotonic()
    request = dict(version=1, request_id=uuid.uuid4().hex, camera=camera,
                   serial="offline", generation=generation, frame_id=str(index),
                   received_monotonic=start, captured_at=None, clock_domain="host_monotonic",
                   image_path=str(source), width=int(image.shape[1]), height=int(image.shape[0]))
    context = getattr(backend, "set_frame_context", None)
    if callable(context):
        context(dict(request, tracking_timestamp=tracking_timestamp) if tracking_timestamp is not None else request)
    detections = backend.predict(image, camera=camera, generation=generation)
    # Offline mode never accepts inferred monocular range as a LiDAR measurement.
    detections = [dict(d, distance_m=None, distance_quality={"reason": "no_pointcloud"},
                       position_m=None, lidar_id=None) for d in detections]
    validate_detections(detections, request["width"], request["height"])
    completed = time.monotonic()
    return make_result(request, detections, completed_monotonic=completed,
                       inference_ms=(completed - start) * 1000)


def run_offline(args, config, *, backend=None):
    import cv2
    import numpy as np
    from .visualization import annotate, resolve_font
    source = Path(args.input).expanduser().resolve()
    if not source.is_file():
        raise FileNotFoundError(f"需要本地输入文件: {source}")
    font = resolve_font(config.get("font"), config.get("font_size", 22))
    output = Path(args.output or f"data/perception/offline/{source.stem}-{uuid.uuid4().hex[:8]}").resolve()
    output.mkdir(parents=True, exist_ok=True)
    if any(output.iterdir()):
        raise ValueError(f"输出目录必须为空，防止覆盖原图: {output}")
    backend = backend if backend is not None else load_backend(config)
    generation = uuid.uuid4().hex
    try:
        reset = getattr(backend, "reset", None)
        if callable(reset):
            reset(args.camera)
        if args.command == "image":
            frame = cv2.imdecode(np.fromfile(str(source), dtype=np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                raise ValueError(f"无法解码图片: {source}")
            result = _infer(backend, frame, source, 0, generation, args.camera)
            annotated = annotate(frame, result["detections"], font=font)
            shutil.copy2(source, output / f"original{source.suffix}")
            _write_image(output / "annotated.png", annotated)
            atomic_json(output / "result.json", result)
            return dict(output=str(output), frames=1, json=str(output / "result.json"),
                        annotated=str(output / "annotated.png"))
        return _run_video(args, source, output, backend, generation, font)
    finally:
        close = getattr(backend, "close", None)
        if callable(close):
            close()


def _run_video(args, source, output, backend, generation, font):
    import cv2
    from .visualization import annotate
    capture = cv2.VideoCapture(str(source))
    writer = None
    temporary_json = output / ".results.json.tmp"
    temporary_video = output / ".annotated.tmp.mp4"
    count = 0
    try:
        if not capture.isOpened():
            raise ValueError(f"无法打开视频: {source}")
        fps = capture.get(cv2.CAP_PROP_FPS)
        if not 0 < fps < 1000:
            raise ValueError("视频帧率无效")
        with temporary_json.open("w", encoding="utf-8") as destination:
            destination.write('[\n')
            while args.max_frames is None or count < args.max_frames:
                ok, frame = capture.read()
                if not ok:
                    break
                if writer is None:
                    height, width = frame.shape[:2]
                    writer = cv2.VideoWriter(str(temporary_video), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height))
                    if not writer.isOpened():
                        raise RuntimeError("无法创建 MP4 视频编码器")
                result = _infer(backend, frame, source, count, generation, args.camera, tracking_timestamp=count / fps)
                result["video_time_s"] = count / fps
                rendered = annotate(frame, result["detections"], font=font)
                writer.write(rendered)
                if count == 0:
                    _write_image(output / "annotated.png", rendered)
                if count:
                    destination.write(',\n')
                json.dump(result, destination, ensure_ascii=False, allow_nan=False)
                count += 1
            destination.write('\n]\n')
            destination.flush()
            os.fsync(destination.fileno())
        if count == 0:
            raise ValueError("视频没有可解码的帧")
        writer.release()
        writer = None
        shutil.copy2(source, output / f"original{source.suffix}")
        os.replace(temporary_video, output / "annotated.mp4")
        os.replace(temporary_json, output / "results.json")
        return dict(output=str(output), frames=count, json=str(output / "results.json"),
                    annotated=str(output / "annotated.mp4"))
    finally:
        capture.release()
        if writer is not None:
            writer.release()
        temporary_json.unlink(missing_ok=True)
        temporary_video.unlink(missing_ok=True)


def selftest(config, *, infer=False, backend=None):
    report = dict(dependencies={name: importlib.util.find_spec(name) is not None
                               for name in ("numpy", "cv2", "PIL", "ultralytics", "torch")},
                  implicit_downloads=False, inference_tested=False)
    model = config.get("model") or os.environ.get("PERCEPTION_MODEL")
    report["model"] = str(Path(model).expanduser().resolve()) if model else None
    report["weights_ready"] = bool(model and Path(model).expanduser().is_file()
                                   and Path(model).suffix.lower() == ".pt"
                                   and Path(model).expanduser().stat().st_size > 0)
    from .visualization import resolve_font
    try:
        selected = resolve_font(config.get("font"), config.get("font_size", 22))
        report["font"] = str(selected.path)
    except (OSError, ValueError) as exc:
        report["font_error"] = str(exc)
    import numpy as np
    with tempfile.TemporaryDirectory(prefix="perception-selftest-") as root:
        exchange = LatestFrameExchange(root)
        frame = np.zeros((64, 96, 3), dtype=np.uint8)
        request = exchange.publish(frame, camera="cam1", serial="selftest", generation="selftest", frame_id="0")
        snapshot = exchange.snapshot("cam1", request)
        report["exchange_ok"] = bool(snapshot is not None and np.array_equal(frame, snapshot[1]))
        if infer:
            active = backend if backend is not None else load_backend(config)
            try:
                result = _infer(active, frame, Path(request["image_path"]), 0, "selftest", "cam1")
                report["inference_tested"] = True
                report["detections"] = len(result["detections"])
            finally:
                close = getattr(active, "close", None)
                if callable(close):
                    close()
    report["ready"] = bool(all(report["dependencies"].values()) and report["weights_ready"]
                           and report["exchange_ok"] and "font_error" not in report)
    return report


def build_parser():
    parser = argparse.ArgumentParser(description="可替换 YOLO 感知：离线图片/视频与独立 worker")
    subparsers = parser.add_subparsers(dest="command", required=True)
    for command in ("image", "video", "pairs", "worker", "selftest"):
        sub = subparsers.add_parser(command)
        sub.add_argument("--config", help="JSON 配置（覆盖默认配置）")
        sub.add_argument("--model", help="预先准备的本地 .pt 权重，默认 PERCEPTION_MODEL")
        sub.add_argument("--device", help="Ultralytics device，例如 cpu 或 0")
        sub.add_argument("--backend", help="可替换后端 package.module:Class")
        if command in ("image", "video", "pairs", "selftest"):
            sub.add_argument("--font", help="本地中文字体路径，默认 PERCEPTION_FONT 或系统 CJK 字体")
            sub.add_argument("--font-size", type=int)
        if command in ("image", "video"):
            sub.add_argument("input")
            sub.add_argument("--output", help="新的或空的输出目录")
            sub.add_argument("--camera", choices=[f"cam{i}" for i in range(1, 11)], default="cam1")
            sub.add_argument("--conf", type=float)
            sub.add_argument("--imgsz", type=int)
            sub.add_argument("--no-tracking", action="store_true")
        if command == "video":
            sub.add_argument("--max-frames", type=int)
        if command == "worker":
            sub.add_argument("--runtime-dir")
            sub.add_argument("--max-age-s", type=float)
            sub.add_argument("--fusion", action="store_true", help="显式启用完整点云融合，失败保留视觉框")
            sub.add_argument("--calibration-session", help="宿主侧原标定会话路径")
            sub.add_argument("--lidar-runtime-dir", help="最新完整点云目录，默认 runtime/clouds")
        if command == "pairs":
            sub.add_argument("--session", required=True, help="宿主侧标定会话路径")
            sub.add_argument("--pairs", required=True, help="包含 request/image_path/clouds/bags 的 JSONL")
            sub.add_argument("--output", required=True, help="新的或空的输出目录")
            sub.add_argument("--max-time-delta", type=float, default=.1)
        if command == "selftest":
            sub.add_argument("--infer", action="store_true", help="显式加载本地模型执行一次推理")
    return parser


def main(argv=None, *, backend=None):
    args = build_parser().parse_args(argv)
    try:
        config = load_config(args.config)
        for key in ("model", "device", "backend", "font", "font_size", "conf", "imgsz", "runtime_dir", "max_age_s",
                    "calibration_session", "lidar_runtime_dir"):
            value = getattr(args, key, None)
            if value is not None:
                config[key] = value
        if getattr(args, "no_tracking", False):
            config["tracking"] = False
        if getattr(args, "fusion", False):
            config["fusion_enabled"] = True
        if getattr(args, "max_frames", None) is not None and args.max_frames <= 0:
            raise ValueError("--max-frames 必须大于 0")
        if args.command == "worker":
            Worker(config, backend=backend).run()
            return 0
        if args.command == "selftest":
            report = selftest(config, infer=args.infer, backend=backend)
            print(json.dumps(report, ensure_ascii=False, allow_nan=False))
            return 0 if report["ready"] else 1
        if args.command == "pairs":
            from .runtime.paired import run_pairs
            print(json.dumps(run_pairs(args, config, backend=backend), ensure_ascii=False))
            return 0
        print(json.dumps(run_offline(args, config, backend=backend), ensure_ascii=False))
        return 0
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(json.dumps({"error": f"{type(exc).__name__}: {exc}"}, ensure_ascii=False), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
