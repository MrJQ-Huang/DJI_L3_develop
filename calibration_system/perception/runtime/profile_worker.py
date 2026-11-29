"""Profile ten logical inputs with real YOLO in a private temporary runtime.

This is an archived-image replay, never a ten-physical-camera acceptance test.
Run with the model venv's Python; only this module's own child is terminated.
No source image resizing, camera access, shared service or runtime lifecycle.
--config selects batch/fusion settings; --interval 0 removes extra submission
throttling. --worker-source loads a saved worker.py in the private child only,
for sequential baseline/optimized comparisons without replacing the package.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import statistics
import subprocess
import sys
import tempfile
import time
import uuid

from .exchange import CAMERAS, LatestFrameExchange, atomic_json, read_json


def distribution(values):
    ordered = sorted(values)
    if not ordered:
        return {"count": 0}
    return dict(count=len(ordered), median=statistics.median(ordered),
                p95=ordered[math.ceil(len(ordered) * .95) - 1], max=ordered[-1])


def worker_configuration(args, runtime, model):
    """Mirror CLI config precedence, always overriding any shared runtime path."""
    defaults = Path(__file__).parents[1] / "configs" / "default.json"
    config = json.loads(defaults.read_text(encoding="utf-8"))
    config_path = getattr(args, "config", None)
    if config_path:
        override = json.loads(Path(config_path).expanduser().read_text(encoding="utf-8"))
        if not isinstance(override, dict):
            raise ValueError("Configuration must be a JSON object")
        config.update(override)
    config.update(runtime_dir=str(runtime), model=str(model), device=args.device, max_age_s=5.)
    if args.calibration_session:
        config.update(fusion_enabled=True,
                      calibration_session=str(Path(args.calibration_session).expanduser().resolve()))
        if args.lidar_runtime_dir:
            config["lidar_runtime_dir"] = str(Path(args.lidar_runtime_dir).expanduser().resolve())
    return config


def run_worker_source(source, config):
    """Child entry point: relative imports work without replacing runtime.worker."""
    import importlib.util
    name = "calibration_system.perception.runtime._profile_worker"
    spec = importlib.util.spec_from_file_location(name, source)
    if spec is None or spec.loader is None:
        raise ValueError(f"Cannot load Python worker source: {source}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module  # Required by dataclasses and module introspection.
    spec.loader.exec_module(module)
    module.Worker(config).run()


def worker_command(args, runtime, model, config, worker_source=None):
    if worker_source is not None:
        bootstrap = ("import json, sys; "
                     "from calibration_system.perception.runtime.profile_worker import run_worker_source; "
                     "run_worker_source(sys.argv[1], json.loads(sys.argv[2]))")
        return [sys.executable, "-c", bootstrap, str(worker_source),
                json.dumps(config, ensure_ascii=False, allow_nan=False)]
    command = [sys.executable, "-m", "calibration_system.perception.cli", "worker",
               "--runtime-dir", str(runtime), "--model", str(model),
               "--device", args.device, "--max-age-s", "5"]
    if getattr(args, "config", None):
        command += ["--config", str(Path(args.config).expanduser().resolve())]
    if args.calibration_session:
        command += ["--fusion", "--calibration-session", config["calibration_session"]]
        if args.lidar_runtime_dir:
            command += ["--lidar-runtime-dir", config["lidar_runtime_dir"]]
    return command


def run(args):
    import cv2
    import numpy as np
    source, model, output = (Path(p).expanduser().resolve()
                             for p in (args.image, args.model, args.output))
    if not source.is_file() or not model.is_file():
        raise ValueError("Prepared local image and model files are required")
    config_path = Path(args.config).expanduser().resolve() if getattr(args, "config", None) else None
    worker_source = (Path(args.worker_source).expanduser().resolve()
                     if getattr(args, "worker_source", None) else None)
    if worker_source is not None and (not worker_source.is_file() or worker_source.suffix != ".py"):
        raise ValueError("--worker-source requires a local saved worker.py source file")
    source_path = worker_source or Path(__file__).with_name("worker.py")
    worker_hash = hashlib.sha256(source_path.read_bytes()).hexdigest()
    config_hash = hashlib.sha256(config_path.read_bytes()).hexdigest() if config_path else None
    frame = cv2.imread(str(source), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    if frame is None:
        raise ValueError("Cannot decode source image")
    generation = uuid.uuid4().hex
    with tempfile.TemporaryDirectory(prefix="perception-profile-") as runtime:
        config = worker_configuration(args, runtime, model)
        output.mkdir(parents=True, exist_ok=False)
        exchange = LatestFrameExchange(runtime, max_age_s=5., frame_format=args.frame_format)
        # Confirm exact pixel preservation before timing and before starting YOLO.
        def publish(camera, frame_id):
            return exchange.publish(frame, camera=camera, serial=f"replay-{camera}",
                generation=generation, frame_id=str(frame_id), received_monotonic=time.monotonic())

        warm = publish("cam1", "warmup")
        assert np.array_equal(exchange.snapshot("cam1", warm)[1], frame)
        command = worker_command(args, runtime, model, config, worker_source)
        rows, publish_ms = [], []
        accepted, expired = dict.fromkeys(CAMERAS, 0), dict.fromkeys(CAMERAS, 0)
        environment = {key: value for key, value in os.environ.items()
                       if key not in ("PYTHONPATH", "PYTHONHOME", "LD_LIBRARY_PATH", "LD_PRELOAD")}
        environment.update(YOLO_OFFLINE="true", YOLO_AUTOINSTALL="false", PYTHONNOUSERSITE="1",
                           PYTHONDONTWRITEBYTECODE="1", OMP_NUM_THREADS="4",
                           YOLO_CONFIG_DIR=str(output / "ultralytics-cache"),
                           MPLCONFIGDIR=str(output / "matplotlib-cache"))
        with (output / "worker.log").open("w") as log:
            worker = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, env=environment)
            try:
                deadline = time.monotonic() + 40
                while True:
                    result = exchange.read_result(warm)
                    if result is not None:
                        if result["error"]:
                            raise RuntimeError(result["error"])
                        break
                    if worker.poll() is not None or time.monotonic() > deadline:
                        raise RuntimeError("Worker warmup failed; inspect worker.log")
                    if time.monotonic() - warm["received_monotonic"] > 5:
                        warm = publish("cam1", "warmup-retry")
                    time.sleep(.01)
                exchange.max_age_s = 1.  # Same strict display acceptance budget.
                pending, next_at = {}, dict.fromkeys(CAMERAS, 0.)
                sequence = dict.fromkeys(CAMERAS, 0)
                started = time.monotonic()
                deadline = started + args.seconds
                while time.monotonic() < deadline:
                    if worker.poll() is not None:
                        raise RuntimeError("Worker exited during profile")
                    for camera in CAMERAS:
                        request = pending.get(camera)
                        if request is not None:
                            result = exchange.read_result(request)
                            if result is not None:
                                if result["error"]:
                                    raise RuntimeError(result["error"])
                                rows.append(dict(camera=camera,
                                    accepted_age_ms=(time.monotonic() - request["received_monotonic"]) * 1000,
                                    source_to_completed_ms=(result['completed_monotonic'] - request['received_monotonic']) * 1000,
                                    batch_size=result.get("batch_size"), batch_ms=result.get("batch_ms"),
                                    detections=len(result["detections"]),
                                    fusion_ms=result.get("fusion_ms", 0.),
                                    fusion_error=result.get("fusion_error"),
                                    fusion_profile=result.get("fusion_profile", {}),
                                    **{key: result[key] for key in (
                                        "queue_ms", "frame_read_ms", "model_ms", "inference_ms")}))
                                accepted[camera] += 1
                                del pending[camera]
                            elif time.monotonic() - request["received_monotonic"] > 1.:
                                expired[camera] += 1
                                del pending[camera]
                        # Refresh monotonic time for EACH camera; serial work must
                        # never stamp later inputs with the beginning of the loop.
                        now = time.monotonic()
                        if camera not in pending and now >= next_at[camera]:
                            sequence[camera] += 1
                            before = time.perf_counter()
                            pending[camera] = publish(camera, sequence[camera])
                            publish_ms.append((time.perf_counter() - before) * 1000)
                            next_at[camera] = now + args.interval
                    time.sleep(.002)
                duration = time.monotonic() - started
            finally:
                worker.terminate()
                try:
                    worker.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    worker.kill()
                    worker.wait()
                    raise RuntimeError("Private worker did not stop gracefully")
        health = read_json(Path(runtime) / "health.json")
        report = dict(kind="real_model_ten_logical_input_profile", physical_camera_acceptance=False,
            input_description="Same archived real image repeated as ten logical cameras; no live capture",
            image=str(source), image_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
            shape=list(frame.shape), lossless_pixels_verified=True,
            model=str(model), model_sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
            device=args.device, frame_format=args.frame_format, command=command,
            worker_source=str(worker_source) if worker_source else None, worker_source_sha256=worker_hash,
            config=str(config_path) if config_path else None, config_sha256=config_hash,
            effective_worker_config=config,
            fusion_enabled=bool(config.get("fusion_enabled")), calibration_session=config.get("calibration_session"),
            duration_s=duration, input_interval_s=args.interval, acceptance_max_age_s=1.,
            accepted=accepted, expired=expired, pending_at_stop=len(pending),
            per_camera_fps={c: accepted[c] / duration for c in CAMERAS},
            aggregate_fps=sum(accepted.values()) / duration,
            publish_ms=distribution(publish_ms),
            timings={key: distribution([row[key] for row in rows if row.get(key) is not None]) for key in (
                "accepted_age_ms", "source_to_completed_ms", "queue_ms", "frame_read_ms", "model_ms",
                "inference_ms", "fusion_ms", "batch_ms", "batch_size")},
            rows=rows, worker_exit_code=worker.returncode, final_health=health,
            graceful_stop=worker.returncode == 0 and health is not None and health.get("state") == "stopped")
        atomic_json(output / "report.json", report)
        print(json.dumps({k: v for k, v in report.items() if k not in ("rows", "command")}, indent=2))
        if not all(accepted.values()) or not report["graceful_stop"]:
            raise RuntimeError("Not every camera completed or worker stop was unclean")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image", required=True)
    parser.add_argument("--model", required=True)
    parser.add_argument("--output", required=True, help="New evidence directory")
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--config", help="JSON configuration passed to the private worker; profile runtime/model/device take precedence")
    parser.add_argument("--worker-source", help="Optional local saved worker.py; loaded only in the private child process")
    parser.add_argument("--seconds", type=float, default=15.)
    parser.add_argument("--interval", type=float, default=.15, help="Per-camera submission interval; 0 means no extra throttle")
    parser.add_argument("--frame-format", choices=("npy", "png"), default="npy")
    parser.add_argument("--calibration-session", help="Optional real host session; enables fusion profiling")
    parser.add_argument("--lidar-runtime-dir", help="Optional read-only cloud source; never publishes clouds")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0 or not math.isfinite(args.interval) or args.interval < 0:
        parser.error("seconds must be positive and finite; interval must be nonnegative and finite")
    run(args)


if __name__ == "__main__":
    main()
