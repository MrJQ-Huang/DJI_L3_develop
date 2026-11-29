#!/usr/bin/env python3
"""Native L head fit with complete-data gates and coordinated CUDA smoke. Never deploy."""
import argparse
from contextlib import contextmanager
import json
from pathlib import Path
import sys
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


@contextmanager
def gpu_slot():
    """Nonblocking coordination only; never changes services or controls."""
    import fcntl
    from scripts.bev.compare_field_modes import require_idle
    runtimes = [SimpleNamespace(runtime_dir=str(ROOT / 'data' / name / 'runtime'))
                for name in ('bev', 'bevfusion')]

    def check():
        return [require_idle(runtime) for runtime in runtimes]

    with (ROOT / 'data/bevfusion/runtime/.offline-gpu.lock').open('a+b') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('offline GPU lock held; no CUDA initialized') from exc
        check()
        yield check


def run(args):
    from scripts.bev.worker import configure_cpu_environment
    configure_cpu_environment()
    from calibration_system.bevfusion.training.contract import load_config, build_plan, sha_file
    config = load_config(args.config)
    if args.command == 'backward-smoke' and config['schema'] != 'bevfusion-native-training-config-v1':
        raise ValueError('backward-smoke requires native-smoke.json')
    output = args.output.resolve()
    allowed = ROOT / 'data/bevfusion/runtime/native-training'
    if output == allowed or not output.is_relative_to(allowed.resolve()):
        raise ValueError('output must be a NEW directory below data/bevfusion/runtime/native-training')
    plan = build_plan(config, session=args.session, data_manifest=args.data_manifest)
    from calibration_system.bevfusion.training import contract
    import calibration_system.bevfusion.training.native as native
    from calibration_system.bevfusion.training import data, full_head, official_demo
    if args.command == 'native-demo-smoke':
        if args.session is not None or args.data_manifest is not None:
            raise ValueError('official demo smoke cannot mix with local session/fit data')
        if config['schema'] != 'bevfusion-native-full-head-config-v1':
            raise ValueError('official demo smoke requires native-full-head.json')
        plan.update(scope='official_nuscenes_demo_loss_smoke', data_identity=official_demo.inspect_official_demo(config),
                    effective_optimizer_steps=1, ready_for_fit=False,
                    fit_blockers=['one public demo smoke is not a local formal fit dataset'])
    source_hashes = {str(Path(path).resolve()): sha_file(path) for path in
                     (args.config, Path(__file__), Path(contract.__file__), Path(native.__file__),
                      Path(data.__file__), Path(full_head.__file__), Path(official_demo.__file__))}
    package_init = Path(contract.__file__).with_name('__init__.py')
    source_hashes[str(package_init.resolve())] = sha_file(package_init)
    source_hashes.update(plan['data_identity']['source_hashes'])
    if args.command in ('native-loss-smoke', 'native-demo-smoke') or (args.command == 'fit' and plan['ready_for_fit']):
        if config['schema'] != 'bevfusion-native-full-head-config-v1':
            raise ValueError('native-loss-smoke/fit requires --config deploy/bevfusion/training/native-full-head.json')
        source_hashes.update(full_head.source_identity(config))
        backend_path = ROOT / 'calibration_system/bevfusion/backend.py'
        source_hashes[str(backend_path)] = sha_file(backend_path)
    output.mkdir(parents=True, exist_ok=False)

    def save(name, value):
        with (output / name).open('x') as stream:
            json.dump(value, stream, indent=2, allow_nan=False)
            stream.write('\n')

    plan = dict(plan, command=args.command, source_hashes=source_hashes)
    save('plan.json', plan)
    report = dict(schema='bevfusion-native-training-result-v1', command=args.command, completed=False,
                  passed=False, formal_training_performed=False, labels_created=False, deployed=False,
                  automatic_deployment=False, source_hashes=source_hashes)
    try:
        if args.command == 'plan' or getattr(args, 'plan_only', False):
            report.update(completed=True, passed=True, status='plan_only',
                          ready_for_fit=plan['ready_for_fit'], fit_blockers=plan['fit_blockers'])
        elif args.command == 'fit' and not plan['ready_for_fit']:
            # Do NOT import torch/MMCV or initialize CUDA when the data/loss
            # adapter is incomplete, regardless of a pilot review budget.
            report.update(completed=True, status='blocked_data' if plan['formal_fit_supported'] else 'unsupported', ready_for_fit=False,
                          reason='; '.join(plan['fit_blockers']))
        else:
            with gpu_slot() as idle_check:
                report['idle_ack'] = idle_check()
                # No torch import or CUDA initialization before shared lock.
                import cv2
                import torch
                import os
                cv2.setNumThreads(int(os.environ['OPENCV_FOR_THREADS_NUM']))
                torch.set_num_threads(int(os.environ['BEV_TORCH_THREADS']))
                torch.set_num_interop_threads(int(os.environ['BEV_TORCH_INTEROP_THREADS']))
                if args.command == 'backward-smoke':
                    result = native.backward_smoke(config, plan, output, idle_check)
                else:
                    result = full_head.train_native_head(config, plan, output, idle_check,
                        synthetic=args.command == 'native-loss-smoke', official_demo=args.command == 'native-demo-smoke')
                report.update(result, completed=True, status=args.command.replace('-', '_'))
    except Exception as exc:
        report.update(completed=False, passed=False, status='failed', error=f'{type(exc).__name__}: {exc}')
        raise
    finally:
        progress_path = output / 'progress.jsonl'
        if progress_path.exists():
            events = [json.loads(line).get('event') for line in progress_path.read_text().splitlines() if line.strip()]
            report['formal_training_performed'] = 'native_fit_step' in events
            report['public_data_optimizer_step_performed'] = 'official_demo_loss_step' in events
        changed = []
        for path, expected in source_hashes.items():
            try:
                preserved = sha_file(path) == expected
            except OSError:
                preserved = False
            if not preserved:
                changed.append(path)
        report['source_preservation_verified'] = not changed
        if changed:
            report.update(completed=False, passed=False, status='source_changed', changed_sources=changed)
        save('result.json', report)
    return report


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('command', choices=['plan', 'backward-smoke', 'native-loss-smoke', 'native-demo-smoke', 'fit'])
    p.add_argument('--config', type=Path, help='default: full-head for fit/native-loss-smoke/native-demo-smoke; smoke otherwise')
    p.add_argument('--plan-only', action='store_true', help='CPU source/data validation only; no Torch/CUDA')
    p.add_argument('--output', type=Path, required=True)
    data = p.add_mutually_exclusive_group()
    data.add_argument('--session', type=Path)
    data.add_argument('--data-manifest', type=Path)
    args = p.parse_args(argv)
    if args.config is None:
        filename = 'native-full-head.json' if args.command in ('fit', 'native-loss-smoke', 'native-demo-smoke') else 'native-smoke.json'
        args.config = ROOT / 'deploy/bevfusion/training' / filename
    result = run(args)
    print(json.dumps({k: result.get(k) for k in ('command', 'completed', 'passed', 'status', 'reason')}, allow_nan=False))
    return 0 if result['passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
