#!/usr/bin/env python3
"""Prepare/review the 20261113 isolated TensorRT candidate; never deploy it.

prepare is CPU/file work only. run requires main's marker and a stopped managed
worker (or explicitly permitted idle worker), and executes GPU jobs serially.
"""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import shutil
import subprocess
import sys

from tensorrt_experiment import (ROOT, GPU_MARKER, environment, gpu_permission,
                                 managed_worker_snapshot, sha256, write_json)

OUTPUT = ROOT / "data/perception/experiments/20261113-tensorrt-sidecar"
PYTHON = ROOT / "data/perception/environments/trt-fp16/bin/python"
MODEL = ROOT / "data/perception/models/yolov8m.pt"
LEGACY = ROOT / "data/perception/verification/trt-rect-20261101/all-exports/manifest.json"
EXPECTED_MODEL = "5d4a90cdc7a21786cc59cd19778e9eafff836df9e2da32524737c7ee6efe4fe5"
VERSION = "10.16.2.10"


def status(state, **details):
    write_json(OUTPUT / "coordination-status.json", dict(
        state=state, updated_utc=datetime.now(timezone.utc).isoformat(),
        gpu_marker=str(GPU_MARKER), gpu_marker_present=GPU_MARKER.is_file(),
        production_enabled=False, **details))


def prepare():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    if sha256(MODEL) != EXPECTED_MODEL:
        raise ValueError("YOLOv8m source checkpoint differs from verified existing exports")
    original = json.loads(LEGACY.read_text())
    if (original["model_sha256"] != EXPECTED_MODEL or original["input_shape"] != [608, 960]
            or original["expected_trt"] != VERSION):
        raise ValueError("Existing export identity does not match this experiment")
    # Snapshot reusable binaries into the new experiment, retaining original .pt
    # paths and receipts. No engine deserialization occurs during preparation.
    reuse = OUTPUT / "reused-export"
    reuse.mkdir(exist_ok=True)
    rows = []
    for row in original["results"]:
        source = Path(row["engine"])
        if sha256(source) != row["engine_sha256"]:
            raise ValueError(f"Existing engine changed: {source}")
        destination = reuse / f"batch{row['batch']}" / "model.engine"
        destination.parent.mkdir(exist_ok=True)
        if not destination.exists():
            shutil.copyfile(source, destination)
        if sha256(destination) != row["engine_sha256"]:
            raise ValueError(f"Reused engine checksum differs: {destination}")
        rows.append(dict(row, engine=str(destination), source_engine=str(source)))
    write_json(reuse / "manifest.json", dict(original, results=rows,
        copied_utc=datetime.now(timezone.utc).isoformat(), reused_existing_exports=True,
        source_manifest=str(LEGACY), source_manifest_sha256=sha256(LEGACY),
        current_gpu_work_performed=False, bindings_unverified_in_current_run=True))
    images_root = ROOT / "data/perception/verification/detection-quality"
    images = [images_root / f"cam{camera}-{index:02d}.png"
              for camera in (5, 6) for index in range(12)]
    images.extend(images_root / f"cam{camera}-00.png" for camera in (1, 2, 3, 4, 7, 8, 9, 10))
    images = [dict(path=str(p), sha256=sha256(p)) for p in images]
    protected_paths = [MODEL, ROOT / "data/perception/local.json", ROOT / ".venv-perception/pyvenv.cfg",
                       ROOT / ".venv-perception/lib/python3.12/site-packages/torch/__init__.py",
                       ROOT / ".venv-perception/lib/python3.12/site-packages/ultralytics/__init__.py"]
    baseline = dict(model=str(MODEL), model_sha256=EXPECTED_MODEL, python=str(PYTHON),
                    expected_trt=VERSION, imgsz=960, input_shape=[608, 960],
                    classes=[0], conf=.30, iou=.70, max_det=300, tracking=False,
                    warmup=10, runs=96, threads=1, images=images,
                    protected_files={str(p): sha256(p) for p in protected_paths if p.is_file()},
                    reused_engine_manifest=str(reuse / "manifest.json"),
                    artifact_policy="review candidate only; no production engine activation",
                    official_references=[
                        "https://docs.nvidia.com/deeplearning/tensorrt/10.x.x/inference-library/precision-control.html",
                        "https://docs.nvidia.com/deeplearning/tensorrt/latest/api/migration/tensorrt-8x-to-10x-python-api-patterns.html"])
    plan = OUTPUT / "plan.json"
    if plan.exists():
        if json.loads(plan.read_text()) != baseline:
            raise ValueError("Existing sidecar plan differs; preserve it and use a new experiment directory")
    else:
        write_json(plan, baseline)
    status("cpu_prepared_waiting_for_main_marker", python=str(PYTHON), plan=str(plan),
           request_to_main="Create the GPU marker with exclusive-window/worker instructions when ready; sidecar never stops or restarts live processes.")
    print(plan)


def run(batches, allow_idle_worker=False):
    permission = gpu_permission()
    worker = managed_worker_snapshot(ROOT / "data/perception/runtime")
    if worker["state"] != "stopped" and not (worker["state"] == "active" and allow_idle_worker):
        status("waiting_for_main_worker_coordination", worker=worker, gpu_permission=permission)
        raise ValueError("Managed worker is active/unknown; main must arrange its GPU-idle window")
    plan = json.loads((OUTPUT / "plan.json").read_text())
    for path, expected in plan["protected_files"].items():
        if sha256(path) != expected:
            raise ValueError(f"Protected input changed since CPU preparation: {path}")
    for image in plan["images"]:
        if sha256(image["path"]) != image["sha256"]:
            raise ValueError(f"Recorded image changed: {image['path']}")
    script = ROOT / "scripts/perception/tensorrt_experiment.py"
    common = [str(PYTHON), "-B", str(script)]
    identity = ["--model", str(MODEL), "--expected-trt", VERSION,
                "--imgsz", "960", "--input-shape", "608", "960", "--batches",
                *map(str, batches), "--execute"]
    if allow_idle_worker:
        identity.append("--allow-idle-worker")
    export = OUTPUT / "fp16-io-export"
    benchmark = OUTPUT / "fp16-io-benchmark"
    if export.exists() or benchmark.exists():
        raise ValueError("Run directories already exist; preserve receipts, never overwrite")
    status("gpu_running_serially", gpu_permission=permission, batches=batches)
    with (OUTPUT / "export-command.log").open("x") as log:
        code = subprocess.run(common + ["export", *identity, "--fp16-io", "--workspace", "4",
                              "--output", str(export)], stdout=log, stderr=subprocess.STDOUT).returncode
    if code:
        status("export_failed_review_receipts", manifest=str(export / "manifest.json"))
        return code
    command = common + ["benchmark", *identity, "--engine-dir", str(export),
        "--output", str(benchmark), "--classes", "0", "--conf", ".30", "--iou", ".70",
        "--max-det", "300", "--require-fp16-input", "--threads", "1",
        "--warmup", str(plan["warmup"]), "--runs", str(plan["runs"]),
        "--images", *[row["path"] for row in plan["images"]]]
    with (OUTPUT / "benchmark-command.log").open("x") as log:
        code = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT).returncode
    if code:
        status("benchmark_failed_review_receipts", manifest=str(benchmark / "manifest.json"))
        return code
    from tensorrt_compare import compare_manifests
    comparison = compare_manifests([benchmark / "manifest.json"])
    write_json(OUTPUT / "comparison.json", comparison)
    protected = {path: dict(before=expected, after=sha256(path), unchanged=sha256(path) == expected)
                 for path, expected in plan["protected_files"].items()}
    write_json(OUTPUT / "protected-inputs-after.json", protected)
    passed = all(row["agreement"]["sample_agreement_pass"] for row in comparison["batches"])
    write_json(OUTPUT / "backend-candidate.json", dict(
        status="awaiting_main_review" if passed else "agreement_failed_requires_review",
        production_enabled=False, accuracy_validated=False,
        backend_api="YoloBackend(config, model=YOLO(local_engine, task='detect')) via existing model injection",
        export_manifest=str(export / "manifest.json"), comparison=str(OUTPUT / "comparison.json"),
        model=str(MODEL), model_sha256=EXPECTED_MODEL,
        runtime_settings={k: plan[k] for k in ("imgsz", "input_shape", "classes", "conf", "iou", "max_det", "tracking")},
        candidates=[dict(batch=row["batch"], engine=row["engine"], sha256=row["engine_sha256"],
                         bindings=row["bindings"], fp16_io=row["fp16_io"])
                    for row in json.loads((export / "manifest.json").read_text())["results"]],
        restrictions=["Static engine batch/shape must match exactly; use separate routing or PyTorch fallback.",
                      "Current production loader still requires .pt; review separate model injection before activation.",
                      "Recorded-image agreement is not ground-truth accuracy or GUI/transport throughput."] ))
    status("complete_awaiting_main_review", comparison=str(OUTPUT / "comparison.json"),
           agreement_pass=passed, protected_inputs_unchanged=all(x["unchanged"] for x in protected.values()))
    print(OUTPUT / "backend-candidate.json")
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("prepare", "run"))
    parser.add_argument("--batches", type=int, nargs="+", choices=(1, 2, 4), default=[1, 2, 4])
    parser.add_argument("--allow-idle-worker", action="store_true",
                        help="requires main's explicit marker instructions permitting the resident idle worker")
    args = parser.parse_args()
    try:
        if args.action == "prepare":
            prepare()
            return 0
        return run(args.batches, args.allow_idle_worker)
    except (OSError, ValueError) as exc:
        print(f"{type(exc).__name__}: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
