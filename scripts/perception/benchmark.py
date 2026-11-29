#!/usr/bin/env python3
"""Offline real YOLO inference; isolated CUDA/CPU processes and JSON evidence."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import socket
import statistics
import subprocess
import sys
import time
import traceback

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "data/perception"


def prevent_network():
    # Python audit hooks reject IP connects/DNS even from transitive imports.
    def audit(event, args):
        if event in {"socket.getaddrinfo", "socket.gethostbyname", "socket.gethostbyaddr"}:
            raise OSError("Offline benchmark: DNS is disabled")
        if event in {"socket.connect", "socket.sendto", "socket.sendmsg"}:
            if args[0].family in {socket.AF_INET, socket.AF_INET6}:
                raise OSError("Offline benchmark: IP networking is disabled")
    sys.addaudithook(audit)


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(value, indent=2, ensure_ascii=False) + "\n")
    temporary.replace(path)


def measure(args):
    prevent_network()
    import cv2
    import torch
    import torchvision
    import ultralytics
    from ultralytics import YOLO

    model_path = Path(args.model).resolve(strict=True)
    gpu = args.device == "cuda"
    info = {
        "python": sys.executable, "python_version": sys.version,
        "torch": torch.__version__, "torch_git_version": torch.version.git_version,
        "torchvision": torchvision.__version__, "cudnn_version": torch.backends.cudnn.version(),
        "ultralytics": ultralytics.__version__, "cuda_runtime": torch.version.cuda,
        "cuda_available": torch.cuda.is_available(), "device": args.device,
        "model": str(model_path), "model_sha256": hashlib.sha256(model_path.read_bytes()).hexdigest(),
        "offline": "Python audit hook rejects DNS and IPv4/IPv6 connects/sendto/sendmsg",
        "imgsz": args.imgsz, "rect": True, "batch": 1, "precision": "FP32", "conf": 0.25,
        "classes": [0, 1, 2, 3, 5, 7], "warmup": args.warmup, "runs": args.runs,
        "wall_timing": "preloaded BGR image -> predict returns, including CUDA synchronization; excludes file I/O",
    }
    if gpu:
        if not torch.cuda.is_available():
            raise RuntimeError("torch.cuda.is_available() is False")
        info.update(gpu=torch.cuda.get_device_name(0), capability=torch.cuda.get_device_capability(0),
                    compiled_arches=torch.cuda.get_arch_list())
        with torch.inference_mode():
            tensor = torch.randn(1, 3, 64, 64, device="cuda")
            conv = torch.nn.Conv2d(3, 8, 3).cuda()(tensor)
            matrix = torch.randn(64, 64, device="cuda")
            product = matrix @ matrix
            assert torch.isfinite(conv).all().item() and torch.isfinite(product).all().item()
            torch.cuda.synchronize()
        info["cuda_conv2d_matmul"] = "passed"
    cv2.setNumThreads(args.threads)
    model = YOLO(str(model_path))
    info["images"] = []
    for image_path in args.images:
        image_path = Path(image_path).resolve(strict=True)
        frame = cv2.imread(str(image_path))
        if frame is None:
            raise RuntimeError(f"Cannot decode {image_path}")

        def predict():
            result = model.predict(frame, device=0 if gpu else "cpu", imgsz=args.imgsz,
                                   classes=info["classes"], conf=0.25, half=False,
                                   verbose=False, save=False, rect=True)[0]
            if gpu:
                torch.cuda.synchronize()
            return result

        started = time.perf_counter()
        result = predict()
        cold_ms = (time.perf_counter() - started) * 1000
        torch.set_num_threads(args.threads)
        for _ in range(args.warmup):
            predict()
        times, stages = [], []
        for _ in range(args.runs):
            started = time.perf_counter()
            result = predict()
            times.append((time.perf_counter() - started) * 1000)
            stages.append(dict(result.speed))
        boxes = result.boxes
        detections = [{"class_id": int(cls), "label": result.names[int(cls)],
                       "confidence": float(conf), "bbox_xyxy": coords}
                      for cls, conf, coords in zip(boxes.cls.cpu().tolist(), boxes.conf.cpu().tolist(),
                                                   boxes.xyxy.cpu().tolist())]
        if not detections:
            raise RuntimeError(f"No person/vehicle detections in {image_path}")
        annotated = args.output.parent / f"{image_path.stem}-{args.device}.jpg"
        if not cv2.imwrite(str(annotated), result.plot()):
            raise RuntimeError(f"Cannot write {annotated}")
        info["images"].append({
            "image": str(image_path), "image_sha256": hashlib.sha256(image_path.read_bytes()).hexdigest(),
            "shape": list(frame.shape), "first_predict_ms": cold_ms, "wall_ms": times,
            "mean_ms": statistics.mean(times), "median_ms": statistics.median(times),
            "p95_ms": sorted(times)[max(0, __import__("math").ceil(len(times) * 0.95) - 1)],
            "fps_serial": 1000 / statistics.mean(times),
            "stage_mean_ms": {key: statistics.mean(stage[key] for stage in stages) for key in stages[0]},
            "detections": detections, "annotated": str(annotated),
        })
    info["threads"] = torch.get_num_threads()
    if gpu:
        info["peak_cuda_allocated_bytes"] = torch.cuda.max_memory_allocated()
    info["status"] = "passed"
    return info


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", choices=["auto", "cuda", "cpu"], default="auto")
    parser.add_argument("--model", default=os.environ.get("PERCEPTION_MODEL", str(DATA / "models/yolov8n.pt")))
    parser.add_argument("--images", nargs="+", default=[str(DATA / "examples/bus.jpg"), str(DATA / "examples/zidane.jpg")])
    parser.add_argument("--runs", type=int, default=20)
    parser.add_argument("--warmup", type=int, default=5)
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--output", type=Path, default=DATA / "benchmarks/benchmark.json")
    args = parser.parse_args()
    if args.runs < 1 or args.warmup < 0 or args.threads < 1:
        parser.error("runs/threads must be positive; warmup must be nonnegative")
    for key, value in {"YOLO_OFFLINE": "true", "YOLO_AUTOINSTALL": "false", "YOLO_VERBOSE": "false",
                       "MPLBACKEND": "Agg", "YOLO_CONFIG_DIR": str(DATA / "ultralytics"),
                       "MPLCONFIGDIR": str(DATA / "matplotlib")}.items():
        os.environ[key] = value
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.device == "auto":
        reports = {}
        for device in ["cuda", "cpu"]:
            output = args.output.with_name(f"{args.output.stem}-{device}.json")
            output.unlink(missing_ok=True)
            command = [sys.executable, str(Path(__file__).resolve()), "--device", device,
                       "--model", args.model, "--runs", str(args.runs), "--warmup", str(args.warmup),
                       "--threads", str(args.threads), "--imgsz", str(args.imgsz), "--output", str(output),
                       "--images", *args.images]
            completed = subprocess.run(command, check=False)
            reports[device] = json.loads(output.read_text()) if output.exists() else {
                "status": "failed", "error": f"process exited {completed.returncode}"}
        reports["selected_device"] = "cuda" if reports["cuda"]["status"] == "passed" else "cpu"
        reports["fallback_reason"] = reports["cuda"].get("error")
        write_json(args.output, reports)
        print(json.dumps({"report": str(args.output), "selected_device": reports["selected_device"],
                          "fallback_reason": reports["fallback_reason"]}))
        return 0 if any(reports[d]["status"] == "passed" for d in ["cuda", "cpu"]) else 1
    try:
        report = measure(args)
    except Exception as exc:
        report = {"status": "failed", "device": args.device, "error": f"{type(exc).__name__}: {exc}",
                  "traceback": traceback.format_exc()}
    write_json(args.output, report)
    print(json.dumps({"device": args.device, "status": report["status"], "error": report.get("error")}))
    return 0 if report["status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
