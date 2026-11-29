"""Offline image + complete-cloud replay with actual inference.

Each JSONL row: {"request": {...}, "image_path": "relative/image.png",
"clouds": ["relative/L1.npz"], "bags": [{"path": "bag", ...read_rosbag options}]}.
image_path may instead live in request. All relative paths are manifest-relative.
Keep capture clock_domain and timestamp (or received_monotonic for a recorded
host_monotonic domain). Execution time is reported separately, never substituted
for capture time. No source images/clouds/session files are written.
"""
import json
import math
import os
from pathlib import Path
import shutil
import time

from ..backends import load_backend
from .exchange import atomic_json, validate_detections, validate_request
from .fusion_adapter import clear_ranges


def source_timestamp(request):
    domain = request.get("clock_domain")
    timestamp = request.get("received_monotonic") if domain == "host_monotonic" else request.get("timestamp")
    if not isinstance(domain, str) or not domain or type(timestamp) not in (int, float):
        raise ValueError("Paired request requires explicit capture clock_domain and timestamp")
    if not math.isfinite(timestamp) or timestamp < 0:
        raise ValueError("Invalid paired capture timestamp")
    return timestamp


def load_pair_clouds(row, manifest, request):
    from ..fusion import load_cloud, read_rosbag
    clouds, errors = [], []
    for filename in row.get("clouds", []):
        try:
            clouds.append(load_cloud(manifest.parent / filename))
        except Exception as exc:
            errors.append(f"{filename}: {type(exc).__name__}: {exc}"[:1000])
    timestamp = source_timestamp(request)
    for spec in row.get("bags", []):
        try:
            options = dict(spec)
            path = manifest.parent / options.pop("path")
            best, delta = None, float("inf")
            for cloud in read_rosbag(path, **options):
                if cloud.clock_domain != request["clock_domain"]:
                    continue
                candidate = abs(timestamp - cloud.timestamp)
                if candidate < delta:
                    best, delta = cloud, candidate
            if best is not None:
                clouds.append(best)
            else:
                errors.append(f"{path}: no cloud in matching clock domain")
        except Exception as exc:
            errors.append(f"bag: {type(exc).__name__}: {exc}"[:1000])
    return clouds, errors


def run_pairs(args, config, *, backend=None, engine=None):
    import cv2
    import numpy as np
    from ..calibration import load_session
    from ..fusion import FusionEngine
    from ..visualization import annotate, resolve_font
    from ..cli import _write_image
    manifest = Path(args.pairs).expanduser().resolve(strict=True)
    output = Path(args.output).expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)
    if any(output.iterdir()):
        raise ValueError("Paired output directory must be empty")
    font = resolve_font(config.get("font"), config.get("font_size", 22))
    session_error = None
    if engine is None:
        try:
            engine = FusionEngine(load_session(Path(args.session).expanduser()),
                                  max_time_delta_s=args.max_time_delta)
        except Exception as exc:
            session_error = f"{type(exc).__name__}: {exc}"[:2000]
    backend = backend if backend is not None else load_backend(config)
    temporary = output / ".results.jsonl.tmp"
    count, accepted, rejected, identities = 0, 0, 0, {}
    try:
        with manifest.open(encoding="utf-8") as source, temporary.open("w", encoding="utf-8") as destination:
            for line_number, line in enumerate(source, 1):
                if not line.strip():
                    continue
                row = json.loads(line)
                request = dict(row["request"])
                filename = row.get("image_path", request.get("image_path"))
                if not isinstance(filename, str) or not filename:
                    raise ValueError(f"Line {line_number}: missing image_path")
                request["image_path"] = filename
                timestamp = source_timestamp(request)
                # Validate V1 identity/dimensions without live freshness gates and
                # without changing the request passed to the fusion engine.
                validate_request(dict(request, clock_domain="host_monotonic", received_monotonic=timestamp,
                                      captured_at=request.get("captured_at")),
                                 max_pixels=config.get("max_pixels", 40_000_000))
                image_path = (manifest.parent / filename).resolve(strict=True)
                frame = cv2.imdecode(np.fromfile(str(image_path), dtype=np.uint8), cv2.IMREAD_COLOR)
                if frame is None or frame.shape[:2] != (request["height"], request["width"]):
                    raise ValueError(f"Line {line_number}: raw image dimensions differ from request")
                camera = request["camera"]
                identity = (request["serial"], request["generation"], request["clock_domain"])
                if identities.get(camera) != identity:
                    reset = getattr(backend, "reset", None)
                    if callable(reset):
                        reset(camera)
                    identities[camera] = identity
                context = getattr(backend, "set_frame_context", None)
                if callable(context):
                    context(request)
                started = time.monotonic()
                detections = backend.predict(frame, camera=camera, generation=request["generation"])
                detections = clear_ranges(detections, "no_cloud")
                validate_detections(detections, request["width"], request["height"])
                inferred = time.monotonic()
                clouds, source_errors = load_pair_clouds(row, manifest, request)
                fusion_error = session_error
                if engine is None:
                    fused = clear_ranges(detections, error=session_error)
                else:
                    try:
                        fused = engine.fuse(request, detections, clouds)
                        validate_detections(fused, request["width"], request["height"])
                    except Exception as exc:
                        fusion_error = f"{type(exc).__name__}: {exc}"[:2000]
                        fused = clear_ranges(detections, error=fusion_error)
                if source_errors:
                    for detection in fused:
                        detection["distance_quality"] = dict(detection["distance_quality"], source_errors=source_errors)
                    fusion_error = "; ".join(filter(None, [fusion_error, *source_errors]))
                completed = time.monotonic()
                folder = output / f"{count:06d}-{camera}"
                folder.mkdir()
                shutil.copy2(image_path, folder / f"original{image_path.suffix}")
                _write_image(folder / "annotated.png", annotate(frame, fused, font=font))
                result = dict(request, detections=fused, error=None, fusion_error=fusion_error,
                              mode="offline_pairs", completed_monotonic=completed,
                              inference_ms=(inferred - started) * 1000,
                              fusion_ms=(completed - inferred) * 1000,
                              annotated=str((folder / "annotated.png").relative_to(output)))
                atomic_json(folder / "result.json", result)
                destination.write(json.dumps(result, ensure_ascii=False, allow_nan=False) + "\n")
                count += 1
                accepted += sum(d["distance_m"] is not None for d in fused)
                rejected += sum(d["distance_m"] is None for d in fused)
            destination.flush()
            os.fsync(destination.fileno())
        if count == 0:
            raise ValueError("Pair manifest contains no images")
        os.replace(temporary, output / "results.jsonl")
        report = dict(output=str(output), frames=count, ranged_detections=accepted,
                      unknown_detections=rejected, json=str(output / "results.jsonl"), session_error=session_error)
        atomic_json(output / "summary.json", report)
        return report
    finally:
        temporary.unlink(missing_ok=True)
        close = getattr(backend, "close", None)
        if callable(close):
            close()
