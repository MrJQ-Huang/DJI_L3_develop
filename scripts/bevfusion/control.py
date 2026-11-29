#!/usr/bin/env python3
"""Write only the independent BEVFusion selection; never start devices."""
import argparse
import fcntl
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from calibration_system.bev.protocol import validate_control
from calibration_system.perception.runtime.exchange import atomic_json, read_json


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('action', choices=['live', 'recorded', 'demo', 'off'])
    p.add_argument('--mode', choices=['L', 'CL'], default='L')
    p.add_argument('--frame', help='Saved recording-relative frame metadata path')
    args = p.parse_args(argv)
    if args.action == 'recorded' and not args.frame:
        p.error('recorded requires --frame')
    runtime = ROOT / 'data/bevfusion/runtime'
    runtime.mkdir(parents=True, exist_ok=True)
    with (runtime / 'manager.lock').open('a+b') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        old = read_json(runtime / 'control.json') or {}
        revision = old.get('revision', 0)
        if type(revision) is not int or revision < 0:
            revision = 0
        control = dict(version=1, enabled=args.action != 'off', mode=args.mode, source='live', revision=revision + 1)
        if args.action == 'recorded':
            control.update(source='replay', replay_kind='recorded', recorded_frame=args.frame)
        elif args.action == 'demo':
            control.update(source='replay', replay_kind='fixture_inference', fixture_id='official_demo')
        validate_control(control)
        atomic_json(runtime / 'control.json', control)
    print(json.dumps(control, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
