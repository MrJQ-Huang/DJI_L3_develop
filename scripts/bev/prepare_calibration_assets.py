#!/usr/bin/env python3
"""Copy only externally linked decoder profiles required by calibration proof.

The BEV container reads independent copies, not the legacy project's SDK tree.
Original session files, paths and parameter bytes remain unchanged.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from calibration_system.perception.calibration import load_session
from calibration_system.perception.runtime.exchange import atomic_json


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', type=Path, default=ROOT / 'data/calibration_integrated/sessions/rig10_dual_lidar_20261029_094139_071969')
    args = parser.parse_args()
    session = load_session(args.session)
    directory = ROOT / 'data/bev/calibration_assets'
    directory.mkdir(parents=True, exist_ok=True)
    mounts, files = {}, []
    for device, profile in session.lidars.items():
        for key in ('correction', 'firetimes'):
            value = profile.get(key)
            if not value:
                continue
            source = Path(value)
            if source.is_relative_to('/workspace'):
                source = ROOT / source.relative_to('/workspace')
            real = source.resolve(strict=True)
            if real.is_relative_to(ROOT):
                continue
            if 'SDK' not in real.parts or real.stat().st_size > 16*1024**2:
                raise ValueError('Unexpected externally linked calibration profile')
            sdk = Path(*real.parts[:real.parts.index('SDK')+1])
            asset = directory / ('sdk-' + hashlib.sha256(str(sdk).encode()).hexdigest()[:12])
            target = asset / real.relative_to(sdk)
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(real, target)
            mounts[str(sdk)] = str(asset.relative_to(ROOT))
            files.append(dict(device=device, kind=key, source=str(real), copy=str(target.relative_to(ROOT)),
                              sha256=hashlib.sha256(target.read_bytes()).hexdigest()))
    manifest = dict(version=1, purpose='independent immutable decoder-profile bytes only, no driver/SDK execution',
        mounts=[dict(source=value, destination=key) for key, value in mounts.items()], files=files)
    atomic_json(directory/'mounts.json', manifest)
    print(json.dumps(manifest, ensure_ascii=False))


if __name__ == '__main__':
    main()
