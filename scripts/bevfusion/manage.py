#!/usr/bin/env python3
"""Host launcher for ONLY the independent official BEVFusion container."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from calibration_system.perception.runtime.exchange import atomic_json, read_json
from scripts.bev.manage import profile_mounts  # Verified decoder copies only; no old lifecycle/control calls.

NAME = 'agps-bevfusion'
IMAGE = 'agps-bevfusion:runtime-20261110'
CONFIG = '/workspace/deploy/bevfusion/configs/frontend.json'
COMMAND = ['python', 'scripts/bevfusion/worker.py', '--config', CONFIG]
PYTHONPATH = '/workspace/data/bevfusion/workspaces/mmdetection3d:/workspace'


def docker(*args, check=True):
    return subprocess.run(['docker', *args], check=check, text=True, stdout=subprocess.PIPE,
                          stderr=subprocess.PIPE, timeout=45)


def inspect_owned():
    result = docker('inspect', NAME, check=False)
    if result.returncode:
        if 'no such' in result.stderr.lower():
            return None
        raise RuntimeError('Cannot inspect independent BEVFusion container: ' + result.stderr)
    info = json.loads(result.stdout)[0]
    image = json.loads(docker('image', 'inspect', IMAGE).stdout)[0]
    mounts = {m['Destination']: m for m in info.get('Mounts', []) if m.get('Type') == 'bind'}
    host, config = info['HostConfig'], info['Config']
    runtime = ROOT / 'data/bevfusion/runtime'
    profiles = {target: source for source, target in profile_mounts()}
    if (config.get('Labels', {}).get('org.agps.service') != 'bevfusion'
            or info.get('Image') != image['Id'] or config.get('Cmd') != COMMAND
            or config.get('User') != f'{os.getuid()}:{os.getgid()}'
            or config.get('Entrypoint') != image['Config'].get('Entrypoint')
            or set(mounts) != {'/workspace', '/workspace/data/bevfusion/runtime', *profiles}
            or Path(mounts.get('/workspace', {}).get('Source', '/')).resolve() != ROOT
            or mounts['/workspace'].get('RW') is not False
            or Path(mounts['/workspace/data/bevfusion/runtime']['Source']).resolve() != runtime
            or mounts['/workspace/data/bevfusion/runtime'].get('RW') is not True
            or any(mounts[target].get('RW') is not False or
                   str(Path(mounts[target]['Source']).resolve()) != source for target, source in profiles.items())
            or host.get('NetworkMode') != 'none' or host.get('ReadonlyRootfs') is not True
            or host.get('Privileged') or host.get('CapAdd') or 'ALL' not in (host.get('CapDrop') or [])
            or not any(v in ('no-new-privileges', 'no-new-privileges=true') for v in host.get('SecurityOpt', []))
            or f'PYTHONPATH={PYTHONPATH}' not in config.get('Env', [])):
        raise RuntimeError('Refuse foreign or incompatible BEVFusion container; no automatic replacement')
    return info


def heartbeat(runtime, since=None):
    status = read_json(runtime / 'status.json') or {}
    stamp = status.get('published_monotonic', -1e20)
    if (type(stamp) in (int, float) and status.get('schema') == 'bev-status'
            and status.get('version') == 1 and status.get('model_id') == 'bevfusion_nuscenes'
            and status.get('state') != 'stopped' and 0 <= time.monotonic() - stamp < 8
            and (since is None or stamp >= since)):
        return status
    return None


def wait_heartbeat(runtime, since, timeout=12):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        status = heartbeat(runtime, since)
        if status:
            return status
        time.sleep(.05)
    raise RuntimeError('No fresh independent BEVFusion heartbeat; check container/image/config')


def wait_disabled(runtime, control, since, timeout=25):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        status = heartbeat(runtime, since)
        if (status and status.get('state') == 'disabled' and status.get('enabled') is False
                and status.get('models_loaded') == []
                and all(status.get('control', {}).get(k) == v for k, v in control.items())):
            return status
        time.sleep(.05)
    raise RuntimeError('BEVFusion has not acknowledged disabled with models_loaded=[]')


def ensure_container(runtime):
    if Path('/.dockerenv').exists():
        raise RuntimeError('Only the host launcher may create/start the BEVFusion container')
    info = inspect_owned()
    if info and info['State']['Running']:
        return
    old = read_json(runtime / 'control.json') or dict(version=1, enabled=False, mode='L', source='live', revision=0)
    atomic_json(runtime / 'control.json', dict(old, enabled=False))
    for name in ('status.json', 'result.json'):
        (runtime / name).unlink(missing_ok=True)
    if info:
        docker('start', NAME)
        return
    assets = [argument for source, target in profile_mounts()
              for argument in ('-v', source + ':' + target + ':ro')]
    # Whole workspace/source/model/profile/decoder copies are RO; only our runtime is RW.
    docker('run', '-d', '--name', NAME, '--init', '--runtime=nvidia', '--gpus', 'all',
           '--user', f'{os.getuid()}:{os.getgid()}', '--network=none', '--read-only',
           '--tmpfs', '/tmp:rw,nosuid,nodev,size=2g', '--shm-size=2g',
           '--cap-drop=ALL', '--security-opt=no-new-privileges',
           '--label', 'org.agps.service=bevfusion', '-w', '/workspace',
           '-e', 'NVIDIA_DRIVER_CAPABILITIES=compute,utility', '-e', f'PYTHONPATH={PYTHONPATH}',
           '-e', 'XDG_CACHE_HOME=/tmp/cache', '-e', 'CUDA_CACHE_PATH=/tmp/cuda',
           '-e', 'TORCH_HOME=/tmp/torch', '-e', 'MPLCONFIGDIR=/tmp/matplotlib',
           '-e', 'PYTHONDONTWRITEBYTECODE=1', '-e', 'NUMBA_CACHE_DIR=/tmp/numba',
           '-v', str(ROOT) + ':/workspace:ro', '-v', str(runtime) + ':/workspace/data/bevfusion/runtime:rw',
           *assets, IMAGE, *COMMAND)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('action', choices=['up', 'start', 'stop', 'down', 'status'], nargs='?', default='status')
    args = p.parse_args(argv)
    runtime = ROOT / 'data/bevfusion/runtime'
    runtime.mkdir(parents=True, exist_ok=True)
    with (runtime / 'manager.lock').open('a+b') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        control = read_json(runtime / 'control.json') or dict(version=1, enabled=False, mode='L', source='live', revision=0)
        if args.action == 'status':
            status = heartbeat(runtime)
            print(json.dumps(status or dict(state='unavailable', reason='no_bevfusion_heartbeat'), ensure_ascii=False))
            return 0 if status else 1
        if args.action in ('stop', 'down'):
            control = dict(control, enabled=False)
            since = time.monotonic()
            atomic_json(runtime / 'control.json', control)
            if args.action == 'down':
                if Path('/.dockerenv').exists():
                    raise RuntimeError('Stop container on the host')
                info = inspect_owned()
                if info and info['State']['Running']:
                    docker('stop', '--time', '20', NAME)
            elif heartbeat(runtime):
                wait_disabled(runtime, control, since)
            print(json.dumps(dict(enabled=False)))
            return 0
        since = time.monotonic()
        if not (runtime / 'control.json').exists():
            atomic_json(runtime / 'control.json', control)
        if not Path('/.dockerenv').exists():
            ensure_container(runtime)
        elif args.action == 'up':
            raise RuntimeError('Create independent BEVFusion container on the host')
        wait_heartbeat(runtime, since)
        if args.action == 'start':
            current = read_json(runtime / 'control.json') or control
            atomic_json(runtime / 'control.json', dict(current, enabled=True))
        print(json.dumps(heartbeat(runtime), ensure_ascii=False))
        return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
        print(str(exc), file=sys.stderr)
        raise SystemExit(1)
