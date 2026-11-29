#!/usr/bin/env python3
"""Select real input or an explicitly labelled dataset-inference demonstration."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from calibration_system.perception.runtime.exchange import atomic_json, read_json


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['live', 'demo', 'off'])
    parser.add_argument('--mode', choices=['L', 'CL'], default='L')
    parser.add_argument('--frame', choices=['00000', '00200', '04673', '05073', '08385'], default='00000')
    args = parser.parse_args()
    runtime = ROOT / 'data/bev/runtime'
    previous = read_json(runtime / 'control.json') or {}
    control = dict(version=1, enabled=args.action != 'off', mode=args.mode,
                   revision=previous.get('revision', 0), source='live')
    if args.action == 'demo':
        control.update(source='replay', replay_kind='fixture_inference', fixture_id=args.frame)
    atomic_json(runtime / 'control.json', control)
    print(json.dumps(control, ensure_ascii=False))


if __name__ == '__main__':
    main()
