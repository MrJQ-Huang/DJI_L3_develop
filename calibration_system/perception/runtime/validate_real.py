"""Reproducible, opt-in real-model CLI evidence; no installs or downloads.

Run with the prepared host venv:
python -m calibration_system.perception.runtime.validate_real --model MODEL.pt
  --images bus.jpg zidane.jpg --output data/perception/verification/vision/cpu --device cpu

A derived still-photo video tests decode/inference/annotation/encoding only. It
does NOT validate moving-object tracking. Supply --video for recorded footage.
"""
import argparse
from collections import Counter
from contextlib import redirect_stderr, redirect_stdout
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import socket
import sys
import time

from .exchange import atomic_json, validate_detections


def prevent_network():
    def audit(event, args):
        if event in {"socket.getaddrinfo", "socket.gethostbyname", "socket.gethostbyaddr"}:
            raise OSError("Real vision validation forbids DNS")
        if event in {"socket.connect", "socket.sendto", "socket.sendmsg"} and args[0].family in (socket.AF_INET, socket.AF_INET6):
            raise OSError("Real vision validation forbids IP networking")
    sys.addaudithook(audit)


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def known_asset(path, digest):
    """Attach the environment agent's pinned source/hash for canonical assets."""
    root = Path(__file__).resolve().parents[3]
    manifest = root / "scripts/perception/assets.json"
    data = root / "data/perception"
    if not manifest.is_file() or not path.is_relative_to(data):
        return None
    relative = path.relative_to(data).as_posix()
    for record in json.loads(manifest.read_text(encoding="utf-8")):
        if record["path"] == relative:
            if digest != record["sha256"]:
                raise ValueError(f"Prepared asset checksum mismatch: {path}")
            return record
    return None


def check_result(result, allowed_classes=None):
    validate_detections(result["detections"], result["width"], result["height"])
    if result["error"] is not None:
        raise AssertionError(result["error"])
    if allowed_classes is not None and any(d["class_id"] not in allowed_classes for d in result["detections"]):
        raise AssertionError("CLI emitted a class outside its configured filter")
    if any(d["distance_m"] is not None or d["position_m"] is not None or d["lidar_id"] is not None for d in result["detections"]):
        raise AssertionError("Image/video CLI fabricated a distance without pointcloud")


def run(args):
    prevent_network()
    from ..cli import main as cli_main, load_config
    from ..visualization import resolve_font
    import cv2
    import torch
    output = Path(args.output).expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)
    if any(output.iterdir()):
        raise ValueError("Validation output directory must be empty")
    os.environ["YOLO_OFFLINE"] = "true"
    os.environ["YOLO_AUTOINSTALL"] = "false"
    os.environ.setdefault("YOLO_CONFIG_DIR", str(output / "ultralytics-cache"))
    os.environ.setdefault("MPLCONFIGDIR", str(output / "matplotlib-cache"))
    os.environ["MPLBACKEND"] = "Agg"
    model = Path(args.model).expanduser().resolve(strict=True)
    images = [Path(path).expanduser().resolve(strict=True) for path in args.images]
    torch.set_num_threads(4)
    cv2.setNumThreads(4)
    versions = {name: importlib.metadata.version(name) for name in ("torch", "torchvision", "ultralytics", "numpy", "pillow")}
    report = dict(status="running", python=sys.executable, versions=versions,
                  model=str(model), model_sha256=sha256(model), device=args.device,
                  classes=load_config().get("classes"),
                  font=str(resolve_font(args.font).path),
                  network="Python audit hook blocks DNS/IP; no operating-system namespace isolation",
                  images=[], video=None, started_unix=time.time(),
                  scope="Functional CLI evidence on real photos, not an accuracy benchmark or ten-camera throughput test")
    report["model_provenance"] = known_asset(model, report["model_sha256"])
    atomic_json(output / "report.json", report)
    shared_args = ["--model", str(model), "--device", args.device]
    if args.font:
        shared_args += ["--font", args.font]

    def invoke(arguments, log):
        started = time.monotonic()
        with log.open("w", encoding="utf-8") as destination, redirect_stdout(destination), redirect_stderr(destination):
            code = cli_main(arguments)
        if code != 0:
            raise RuntimeError(f"CLI returned {code}; see {log}")
        return (time.monotonic() - started) * 1000

    try:
        for index, source in enumerate(images):
            digest = sha256(source)
            target = output / f"image-{index:02d}-{source.stem}"
            elapsed = invoke(["image", str(source), "--output", str(target), *shared_args],
                             output / f"image-{index:02d}.log")
            result = json.loads((target / "result.json").read_text())
            check_result(result, report["classes"])
            labels = dict(Counter(d["label"] for d in result["detections"]))
            if not labels:
                raise AssertionError(f"Real image has no detections: {source}")
            expected = {"bus": {"person", "bus"}, "zidane": {"person"}}.get(source.stem, set())
            if not expected.issubset(labels):
                raise AssertionError(f"Expected {expected} in {source}, got {labels}")
            if sha256(source) != digest or sha256(target / f"original{source.suffix}") != digest:
                raise AssertionError("Original image changed")
            annotation = cv2.imread(str(target / "annotated.png"))
            if annotation is None or annotation.shape[:2] != (result["height"], result["width"]):
                raise AssertionError("Annotated dimensions differ from raw image")
            if not (annotation != cv2.imread(str(source))).any():
                raise AssertionError("Annotated output did not draw any real detection")
            report["images"].append(dict(source=str(source), source_sha256=digest,
                provenance=known_asset(source, digest),
                width=result["width"], height=result["height"], labels=labels,
                confidence_min=min(d["confidence"] for d in result["detections"]),
                confidence_max=max(d["confidence"] for d in result["detections"]),
                inference_ms=result["inference_ms"], cli_wall_ms=elapsed,
                detections=result["detections"], annotated=str(target / "annotated.png"),
                json=str(target / "result.json"), original_preserved=True))
            atomic_json(output / "report.json", report)
        if args.video:
            video = Path(args.video).expanduser().resolve(strict=True)
            kind = "user_supplied_video_provenance_not_independently_verified"
        else:
            video = output / "derived-photo-clip.avi"
            pixels = cv2.imread(str(images[0]))
            height, width = pixels.shape[:2]
            writer = cv2.VideoWriter(str(video), cv2.VideoWriter_fourcc(*"MJPG"), 10., (width, height))
            try:
                if not writer.isOpened():
                    raise RuntimeError("MJPG encoder unavailable")
                for _ in range(8):
                    writer.write(pixels)
            finally:
                writer.release()
            kind = "eight_repeated_real_photo_frames_not_recorded_motion"
        digest = sha256(video)
        target = output / "video"
        elapsed = invoke(["video", str(video), "--output", str(target), "--max-frames", str(args.max_frames), *shared_args],
                         output / "video.log")
        results = json.loads((target / "results.json").read_text())
        if not results:
            raise AssertionError("Video CLI produced no frame results")
        for result in results:
            check_result(result, report["classes"])
        if sha256(video) != digest or sha256(target / f"original{video.suffix}") != digest:
            raise AssertionError("Original video changed")
        capture = cv2.VideoCapture(str(target / "annotated.mp4"))
        decoded = 0
        try:
            while capture.read()[0]:
                decoded += 1
        finally:
            capture.release()
        if decoded != len(results):
            raise AssertionError("Annotated video/JSON frame count differs")
        tracked = [{(d["class_id"], d["track_id"]) for d in row["detections"] if d["track_id"] is not None}
                   for row in results]
        common = set.intersection(*tracked) if tracked else set()
        if not args.video and not common:
            raise AssertionError("Repeated-photo clip lost every track")
        report["video"] = dict(source=str(video), source_sha256=digest, evidence_kind=kind,
                               frames=len(results), annotated_decoded_frames=decoded,
                               continuous_tracks=sorted(common), cli_wall_ms=elapsed,
                               per_frame_inference_ms=[r["inference_ms"] for r in results],
                               annotated=str(target / "annotated.mp4"), json=str(target / "results.json"),
                               original_preserved=True)
        report["status"] = "passed"
    except Exception as exc:
        report.update(status="failed", error=f"{type(exc).__name__}: {exc}")
        raise
    finally:
        report["completed_unix"] = time.time()
        atomic_json(output / "report.json", report)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True)
    parser.add_argument("--images", nargs="+", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--font")
    parser.add_argument("--video", help="Optional actual recorded footage; otherwise a labelled still-photo clip")
    parser.add_argument("--max-frames", type=int, default=30)
    args = parser.parse_args(argv)
    if args.max_frames < 1:
        parser.error("max-frames must be positive")
    report = run(args)
    print(json.dumps({"status": report["status"], "report": str(Path(args.output) / "report.json")}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
