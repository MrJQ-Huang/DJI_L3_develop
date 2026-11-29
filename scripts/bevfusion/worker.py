#!/usr/bin/env python3
"""Isolated BEVFusion worker; no model import until a real enabled selection."""
import argparse
import json
from pathlib import Path
import signal
import sys
import threading

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.bev.worker import configure_cpu_environment


def cpu_budget_backend_factory(budget):
    initialized = False
    lock = threading.Lock()

    def factory(config, mode):
        nonlocal initialized
        with lock:
            if not initialized:
                import cv2
                import torch
                cv2.setNumThreads(int(budget['OPENCV_FOR_THREADS_NUM']))
                torch.set_num_threads(int(budget['BEV_TORCH_THREADS']))
                torch.set_num_interop_threads(int(budget['BEV_TORCH_INTEROP_THREADS']))
                initialized = True
        if getattr(config,'runtime_optimization_manifest',None):
            from calibration_system.bevfusion.optimized_backend import OptimizedBackend
            return OptimizedBackend(config,mode=mode)
        from calibration_system.bevfusion.backend import OfficialBackend
        return OfficialBackend(config, mode=mode)

    return factory


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', type=Path, default=ROOT / 'deploy/bevfusion/configs/frontend.json')
    p.add_argument('--path-map', action='append', default=[])
    p.add_argument('--once', action='store_true')
    args = p.parse_args(argv)
    mappings = {}
    for item in args.path_map:
        source, separator, target = item.partition('=')
        if not separator or not Path(source).is_absolute() or not Path(target).is_absolute():
            p.error('--path-map requires absolute HOST=CONTAINER')
        mappings[source] = target
    budget = configure_cpu_environment()
    from calibration_system.bevfusion.config import BevFusionConfig
    from calibration_system.bevfusion.service import BevFusionService
    config = BevFusionConfig.from_file(args.config, path_mappings=mappings) if args.config else BevFusionConfig()
    from calibration_system.bevfusion.runtime_profile import select_runtime_profile
    config = select_runtime_profile(config)
    service = BevFusionService(config, backend_factory=cpu_budget_backend_factory(budget))
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, service.stop)
    print('BEVFusion CPU budget: ' + json.dumps(budget), file=sys.stderr, flush=True)
    try:
        return service.run(once=args.once)
    except BlockingIOError:
        print('BEVFusion worker already owns this runtime', file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
