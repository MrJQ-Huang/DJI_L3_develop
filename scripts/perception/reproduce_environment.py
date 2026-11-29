#!/usr/bin/env python3
"""Rebuild a disposable isolated venv offline and exercise real imports/inference/worker."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import uuid
import venv

from environment_manifest import ROOT, entries, sha256


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--wheelhouse', type=Path, default=ROOT / 'data/perception/wheels')
    args = parser.parse_args()
    locked = entries()
    wheelhouse = args.wheelhouse.resolve()
    for item in locked:
        wheel = wheelhouse / item['filename']
        if not wheel.is_file() or sha256(wheel) != item['sha256']:
            raise SystemExit(f'Missing/corrupt wheel {item["name"]}; first run prepare_wheels.py')
    destination = ROOT / 'data/perception/deployment-check' / uuid.uuid4().hex[:10]
    destination.mkdir(parents=True)
    (destination / '.deployment-test-environment').touch()
    report = {'destination': str(destination), 'offline_install': True, 'verified_wheels': len(locked), 'stages': []}
    print(f'Reproduction evidence: {destination}', flush=True)
    env = os.environ.copy()
    for key in list(env):
        if key in {'PYTHONHOME', 'PYTHONPATH', 'LD_LIBRARY_PATH', 'LD_PRELOAD'} or key.startswith(('ROS_', 'AMENT_', 'COLCON_')):
            env.pop(key)
    env.update(PYTHONNOUSERSITE='1', PIP_NO_INDEX='1', PIP_DISABLE_PIP_VERSION_CHECK='1',
               PIP_REQUIRE_VIRTUALENV='1', HTTP_PROXY='http://127.0.0.1:9', HTTPS_PROXY='http://127.0.0.1:9',
               http_proxy='http://127.0.0.1:9', https_proxy='http://127.0.0.1:9', NO_PROXY='', no_proxy='',
               YOLO_OFFLINE='true', YOLO_AUTOINSTALL='false', YOLO_VERBOSE='false', MPLBACKEND='Agg',
               YOLO_CONFIG_DIR=str(ROOT / 'data/perception/ultralytics'),
               MPLCONFIGDIR=str(ROOT / 'data/perception/matplotlib'),
               PERCEPTION_MODEL=str(ROOT / 'data/perception/models/yolov8n.pt'))

    def run(stage, command, timeout=600):
        print(f'Running: {stage}', flush=True)
        with (destination / f'{stage}.log').open('w') as log:
            completed = subprocess.run(command, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT, timeout=timeout)
        report['stages'].append({'name': stage, 'exit_code': completed.returncode})
        if completed.returncode:
            raise RuntimeError(f'{stage} failed; see {destination / (stage + ".log")}')

    try:
        venv.EnvBuilder(with_pip=True).create(destination / '.venv')
        python = str(destination / '.venv/bin/python')
        env['PERCEPTION_PYTHON'] = python
        for kind, bootstrap in [('bootstrap', True), ('runtime', False)]:
            requirement = destination / f'{kind}.lock.txt'
            lines = ['--no-index']
            for item in locked:
                if item['bootstrap'] == bootstrap:
                    lines.append(f'{item["name"]} @ {(wheelhouse / item["filename"]).as_uri()} --hash=sha256:{item["sha256"]}')
            requirement.write_text('\n'.join(lines) + '\n')
            run(kind, [python, '-m', 'pip', 'install', '--no-index', '--no-cache-dir', '--require-hashes',
                       '--report', str(destination / f'{kind}-install.json'), '-r', str(requirement)])
        run('integrity', [python, str(ROOT / 'scripts/perception/check_environment.py'), '--assets',
                          '--wheelhouse', str(wheelhouse), '--output', str(destination / 'integrity.json')])
        run('negative-checks', [python, str(ROOT / 'scripts/perception/test_environment_checks.py'), '--python', python])
        run('inference', [python, str(ROOT / 'scripts/perception/benchmark.py'), '--runs', '3', '--warmup', '1',
                          '--output', str(destination / 'inference.json')])
        inference = json.loads((destination / 'inference.json').read_text())
        if any(inference[device]['status'] != 'passed' for device in ('cpu', 'cuda')):
            raise RuntimeError('Thor reproduction requires real CPU and CUDA inference to pass')
        run('worker', [python, str(ROOT / 'scripts/perception/smoke_worker.py'), '--device', 'cpu'])
        report.update(passed=True, python=python)
    except Exception as exc:
        report.update(passed=False, error=f'{type(exc).__name__}: {exc}')
    finally:
        (destination / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, ensure_ascii=False))
    return 0 if report.get('passed') else 1


if __name__ == '__main__':
    raise SystemExit(main())
