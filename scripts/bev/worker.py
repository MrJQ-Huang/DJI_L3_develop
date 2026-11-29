#!/usr/bin/env python3
"""Independent BEV worker. Run inside the isolated BEV runtime for inference."""
import argparse
from dataclasses import replace
import json
import os
from pathlib import Path
import signal
import sys
import threading

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

CPU_ENV_DEFAULTS = (
    ("OPENBLAS_NUM_THREADS", 1), ("MKL_NUM_THREADS", 1),
    ("BLIS_NUM_THREADS", 1), ("VECLIB_MAXIMUM_THREADS", 1),
    ("NUMEXPR_NUM_THREADS", 1), ("OMP_NUM_THREADS", 2),
    ("OPENCV_FOR_THREADS_NUM", 4), ("BEV_TORCH_THREADS", 2),
    ("BEV_TORCH_INTEROP_THREADS", 1),
)


def configure_cpu_environment(environ=None):
    """Apply worker-local defaults before importing service/NumPy/native pools.

    Explicit environment overrides are honored, bounded to integers1..64.
    Validation is atomic: an invalid override does not partially change env.
    Importing this script as a module never changes the caller's environment.
    """
    environ = os.environ if environ is None else environ
    values = {}
    for name, default in CPU_ENV_DEFAULTS:
        raw = environ.get(name, str(default))
        if (not isinstance(raw, str) or not raw.isascii() or not raw.isdecimal()
                or not 1 <= int(raw) <= 64):
            raise ValueError(f"{name} must be an integer from1 to64")
        values[name] = str(int(raw))
    environ.update(values)
    return values


def cpu_budget_backend_factory(budget):
    """Keep Torch/OpenCV lazy; configure native pools before model construction."""
    lock = threading.Lock()
    initialized = False

    def factory(config, mode):
        nonlocal initialized
        with lock:
            if not initialized:
                import cv2
                cv2.setNumThreads(int(budget["OPENCV_FOR_THREADS_NUM"]))
                import torch
                torch.set_num_threads(int(budget["BEV_TORCH_THREADS"]))
                # Only once: PyTorch forbids resetting its inter-op pool after
                # work starts. This occurs before importing/constructing runtime.
                torch.set_num_interop_threads(int(budget["BEV_TORCH_INTEROP_THREADS"]))
                initialized = True
        from calibration_system.bev.backend import BundleBackend
        return BundleBackend(config, mode)

    return factory


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", help="Explicit version-1 JSON config; relative paths use its directory")
    parser.add_argument("--runtime-dir", help="Override BEV output/control directory")
    parser.add_argument("--exchange", help="Camera exchange (default: data/bev/runtime/frames)")
    parser.add_argument("--clouds", help="Existing full cloud history (default: data/perception/runtime/clouds)")
    parser.add_argument("--bundle-dir", help="Extracted executable bundle directory")
    parser.add_argument("--calibration-session", "--session", dest="calibration_session", help="Explicit calibration session")
    parser.add_argument("--geometry-profile", help="Explicit measured model-reference profile")
    parser.add_argument("--device", help="Model device, for example cuda:0")
    parser.add_argument("--path-map", action="append", default=[], metavar="HOST=CONTAINER",
                        help="Explicit absolute path prefix mapping, e.g. /host/repo=/workspace")
    parser.add_argument("--once", action="store_true", help="One bounded poll for diagnostics")
    args = parser.parse_args(argv)
    mappings = {}
    for mapping in args.path_map:
        if "=" not in mapping:
            parser.error("--path-map requires HOST=CONTAINER")
        source, target = mapping.split("=", 1)
        if not Path(source).is_absolute() or not Path(target).is_absolute():
            parser.error("--path-map prefixes must be absolute")
        mappings[source] = target
    try:
        budget = configure_cpu_environment()
    except ValueError as exc:
        parser.error(str(exc))
    # Keep this order: even an indirect NumPy import must observe BLAS/OMP
    # limits. OpenCV observes its env limit on first import before prepare_frame.
    from calibration_system.bev.config import BevConfig
    from calibration_system.bev.service import BevService
    print("BEV CPU thread budget: " + json.dumps(budget, sort_keys=True), file=sys.stderr, flush=True)
    config = BevConfig.from_file(args.config, path_mappings=mappings) if args.config else BevConfig(
        runtime_dir=str(ROOT / "data/bev/runtime"), exchange=str(ROOT / "data/bev/runtime/frames"),
        clouds=str(ROOT / "data/perception/runtime/clouds"),
        bundle_dir=str(ROOT / "data/bev/workspaces/20261105/bev_vehicle_bundle"), path_mappings=mappings)
    if args.runtime_dir:
        config = replace(config, runtime_dir=args.runtime_dir)
    if args.exchange:
        config = replace(config, exchange=args.exchange)
    if args.clouds:
        config = replace(config, clouds=args.clouds)
    for key in ("bundle_dir", "calibration_session", "geometry_profile", "device"):
        if getattr(args, key):
            config = replace(config, **{key: getattr(args, key)})
    service = BevService(config, backend_factory=cpu_budget_backend_factory(budget))
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, service.stop)
    try:
        return service.run(once=args.once)
    except BlockingIOError:
        print("BEV worker already owns this runtime directory", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
