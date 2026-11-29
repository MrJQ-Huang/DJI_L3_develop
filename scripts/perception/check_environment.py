#!/usr/bin/env python3
"""Verify isolation, exact locked versions, dependency metadata, imports and installed RECORDs."""
import argparse
import base64
import hashlib
import importlib
import importlib.metadata
import json
import os
from pathlib import Path
import platform
import subprocess
import sys

from environment_manifest import ROOT, canonical, entries, sha256


def inspect_environment(*, quick=False, wheelhouse=None, assets=False):
    errors = []
    prefix = Path(sys.prefix).resolve()
    cfg = prefix / 'pyvenv.cfg'
    isolated = (sys.prefix != sys.base_prefix and cfg.is_file()
                and 'include-system-site-packages = false' in cfg.read_text()
                and not any('/opt/ros' in p or ('site-packages' in p and not Path(p).resolve().is_relative_to(prefix))
                            or ('dist-packages' in p and not Path(p).resolve().is_relative_to(prefix)) for p in sys.path))
    if not isolated:
        errors.append('Interpreter is not isolated from system/user/ROS packages')
    if platform.machine() != 'aarch64' or sys.version_info[:2] != (3, 12):
        errors.append('Lock requires aarch64 CPython 3.12')
    wanted = {item['name']: item for item in entries()}
    installed = {}
    for dist in importlib.metadata.distributions():
        name = canonical(dist.metadata['Name'])
        if name in installed:
            errors.append(f'Duplicate distribution: {name}')
        installed[name] = dist
    for name, item in wanted.items():
        actual = installed[name].version if name in installed else None
        if actual != item['version']:
            errors.append(f'Version drift: {name}: expected {item["version"]}, got {actual}')
    extras = sorted(set(installed) - set(wanted))
    if extras:
        errors.append(f'Unpinned installed packages: {extras}')
    pip_env = os.environ.copy()
    for key in ('PYTHONHOME', 'PYTHONPATH'):
        pip_env.pop(key, None)
    pip_env['PYTHONNOUSERSITE'] = '1'
    result = subprocess.run([sys.executable, '-m', 'pip', 'check'], env=pip_env, capture_output=True, text=True)
    output = (result.stdout + result.stderr).strip()
    known = False
    if result.returncode and output == 'nvidia-cusparselt-cu13 0.8.0 is not supported on this platform' and platform.machine() == 'aarch64':
        dist = installed.get('nvidia-cusparselt-cu13')
        known = bool(dist and dist.version == '0.8.0' and 'Tag: py3-none-manylinux2014_sbsa' in (dist.read_text('WHEEL') or ''))
    if result.returncode and not known:
        errors.append('pip check: ' + output)
    for key, value in {'YOLO_OFFLINE': 'true', 'YOLO_AUTOINSTALL': 'false', 'YOLO_VERBOSE': 'false',
                       'MPLBACKEND': 'Agg', 'YOLO_CONFIG_DIR': str(ROOT / 'data/perception/ultralytics'),
                       'MPLCONFIGDIR': str(ROOT / 'data/perception/matplotlib')}.items():
        os.environ[key] = value
    origins = {}
    modules = ('torch', 'torchvision', 'ultralytics', 'numpy', 'cv2', 'PIL', 'scipy', 'yaml', 'lap', 'polars') if isolated else ()
    for name in modules:
        try:
            module = importlib.import_module(name)
            origin = Path(module.__file__).resolve()
            origins[name] = str(origin)
            if not origin.is_relative_to(prefix):
                errors.append(f'Import outside venv: {name}: {origin}')
        except Exception as exc:
            errors.append(f'Import failed: {name}: {type(exc).__name__}: {exc}')
    hashed = unhashed = byte_count = 0
    if not quick:
        for name, dist in installed.items():
            files = dist.files
            if files is None:
                errors.append(f'Missing RECORD: {name}')
                continue
            for item in files:
                if item.hash is None:
                    unhashed += 1
                    continue
                path = Path(dist.locate_file(item)).resolve()
                if not path.is_relative_to(prefix):
                    errors.append(f'RECORD path outside venv: {name}: {item}')
                    continue
                try:
                    with path.open('rb') as stream:
                        digest = hashlib.file_digest(stream, item.hash.mode).digest()
                    actual = base64.urlsafe_b64encode(digest).rstrip(b'=').decode()
                    if actual != item.hash.value:
                        errors.append(f'Installed file hash mismatch: {name}: {item}')
                    hashed += 1
                    byte_count += path.stat().st_size
                except OSError as exc:
                    errors.append(f'Installed file unreadable: {name}: {item}: {exc}')
    wheels_verified = 0
    if wheelhouse:
        for item in wanted.values():
            path = wheelhouse / item['filename']
            if not path.is_file() or sha256(path) != item['sha256']:
                errors.append(f'Missing/corrupt locked wheel: {item["name"]}')
            else:
                wheels_verified += 1
    if assets:
        for item in json.loads((ROOT / 'scripts/perception/assets.json').read_text()):
            path = ROOT / 'data/perception' / item['path']
            if not path.is_file() or sha256(path) != item['sha256']:
                errors.append(f'Missing/corrupt asset: {item["path"]}')
    return dict(python=sys.executable, isolated_venv=isolated, python_version=platform.python_version(),
                pinned_packages=len(wanted), installed_packages=len(installed), import_origins=origins,
                pip_check_exit_code=result.returncode, pip_check_output=output,
                known_upstream_wheel_tag_warning=known, record_files_verified=hashed,
                record_bytes_verified=byte_count, record_unhashed_entries=unhashed,
                record_check_skipped=quick, wheels_verified=wheels_verified, assets_checked=assets,
                errors=errors, dependency_check_ok=not errors)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--quick', action='store_true', help='Skip installed RECORD file hashes')
    parser.add_argument('--wheelhouse', type=Path)
    parser.add_argument('--assets', action='store_true')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    report = inspect_environment(quick=args.quick, wheelhouse=args.wheelhouse, assets=args.assets)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n')
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report['dependency_check_ok'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
