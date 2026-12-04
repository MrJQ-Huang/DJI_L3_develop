"""Headless live AT128 3D inference worker for Air-Ground fusion (no Qt imports)."""

import argparse
import gc
import json
import os
from pathlib import Path
import signal
import sys
from threading import Event, Lock, Thread
import time
import uuid

import numpy as np

from .engine import Engine
from .inputs import decode_wire, prepare_detection, restrict_predictions, rigid_transform
from .live import LiveSource


ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT / 'data/xsim_pointpillars'


def default_precision(base=BASE):
    try:
        report = json.loads((Path(base) / 'acceleration_validation.json').read_text())
        selected = report['selected_precision']
        if selected in ('tf32', 'fp16') and report['candidates'][selected]['accepted']:
            return selected
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return 'fp32'


def atomic_write_json(path, payload):
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    temp = target.with_name(f'.{target.name}.{uuid.uuid4().hex}.tmp')
    try:
        temp.write_text(json.dumps(payload, ensure_ascii=False, allow_nan=False) + '\n')
        temp.replace(target)
    finally:
        temp.unlink(missing_ok=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True, help='Atomic latest prediction JSON path')
    parser.add_argument('--container', default='agps')
    parser.add_argument('--precision', choices=('fp32', 'tf32', 'fp16'), default=None)
    parser.add_argument('--base', type=Path, default=BASE)
    parser.add_argument('--xmax', type=float, default=28.0)
    parser.add_argument('--ymax', type=float, default=15.0)
    parser.add_argument('--log', type=Path, default=None)
    args = parser.parse_args(argv)

    base = args.base.resolve()
    precision = args.precision or default_precision(base)
    bounds_lock = Lock()
    bounds = [0.0, -abs(float(args.ymax)), max(4.0, float(args.xmax)), abs(float(args.ymax))]
    stop_event = Event()

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop_event.set())

    def listen_stdin():
        for raw_line in sys.stdin:
            line = raw_line.strip()
            if not line:
                continue
            if line == 'stop':
                break
            try:
                cmd = json.loads(line)
            except ValueError:
                continue
            if isinstance(cmd, dict) and 'bounds' in cmd:
                candidate = cmd['bounds']
                if (isinstance(candidate, list) and len(candidate) == 4
                        and all(isinstance(v, (int, float)) and np.isfinite(v) for v in candidate)
                        and candidate[0] < candidate[2] and candidate[1] < candidate[3]):
                    with bounds_lock:
                        bounds[:] = [float(v) for v in candidate]
        stop_event.set()

    Thread(target=listen_stdin, daemon=True).start()

    output = args.output.resolve()
    log_path = (args.log or output.with_name('xsim_ros_source.log')).resolve()
    log_path.parent.mkdir(parents=True, exist_ok=True)
    transform = rigid_transform(None)
    engine = None
    source = None
    processed = 0
    first_done = None

    try:
        atomic_write_json(output, {
            'state': 'starting',
            'precision': precision,
            'updated_monotonic': time.monotonic(),
            'pid': os.getpid(),
        })
        engine = Engine(base / 'runtime/L4DR', base / 'models/pointpillar_20_4_4.yaml',
                        base / 'models/job3999_epoch70.pth', precision=precision)
        if stop_event.is_set():
            return 0
        source = LiveSource(args.container, False, log_path)
        atomic_write_json(output, {
            'state': 'waiting_cloud',
            'precision': precision,
            'updated_monotonic': time.monotonic(),
            'pid': os.getpid(),
        })
        previous = 0
        last_waiting_report = 0.0
        while not stop_event.is_set():
            try:
                seq, meta, payload = source.read(after=previous, timeout=0.25)
            except TimeoutError:
                now = time.monotonic()
                if now - last_waiting_report >= 1.5:
                    last_waiting_report = now
                    atomic_write_json(output, {
                        'state': 'waiting_cloud',
                        'precision': precision,
                        'updated_monotonic': now,
                        'pid': os.getpid(),
                    })
                continue
            if stop_event.is_set():
                break
            begin = time.monotonic()
            meta = dict(meta, source_sequence=seq, skipped_since_previous=max(0, seq - previous - 1))
            previous = seq
            with bounds_lock:
                active_bounds = tuple(bounds)
            raw = decode_wire(meta, payload)
            _, _, model_points, counts = prepare_detection(raw, transform, bounds=active_bounds)
            prepared = time.monotonic()
            native_pred, timing = engine.predict(model_points, f'frame{seq:08d}')
            pred = restrict_predictions(native_pred, bounds=active_bounds)
            done = time.monotonic()
            if first_done is None:
                first_done = done
            processed += 1
            hz = (processed - 1) / (done - first_done) if processed > 1 and done > first_done else None
            timing = dict(
                timing,
                decode_transform_crop_ms=(prepared - begin) * 1000.0,
                receive_to_prediction_ms=(done - meta['received_monotonic']) * 1000.0,
                inference_hz=hz,
            )
            atomic_write_json(output, {
                'state': 'running',
                'pid': os.getpid(),
                'sequence': seq,
                'updated_monotonic': done,
                'source': meta,
                'counts': counts,
                'timings': timing,
                'precision': precision,
                'model_from_input': transform.tolist(),
                'detection_xy_m': list(active_bounds),
                'pred_boxes': pred['pred_boxes'].tolist(),
                'pred_scores': pred['pred_scores'].tolist(),
                'pred_labels': pred['pred_labels'].tolist(),
            })
        return 0
    except Exception as exc:
        atomic_write_json(output, {
            'state': 'failed',
            'error': str(exc)[:300],
            'updated_monotonic': time.monotonic(),
            'pid': os.getpid(),
        })
        print(f'XSIM headless live failed: {exc}', file=sys.stderr, flush=True)
        return 1
    finally:
        if source is not None:
            try:
                source.close()
            except Exception:
                pass
        if stop_event.is_set():
            try:
                atomic_write_json(output, {
                    'state': 'stopped',
                    'updated_monotonic': time.monotonic(),
                })
            except OSError:
                pass
        if engine is not None:
            del engine
            gc.collect()
            if 'torch' in sys.modules:
                sys.modules['torch'].cuda.empty_cache()


if __name__ == '__main__':
    raise SystemExit(main())
