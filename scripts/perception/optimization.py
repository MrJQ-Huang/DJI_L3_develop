#!/usr/bin/env python3
"""Select or roll back a qualified isolated worker without editing local.json."""
import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
RUNTIME = ROOT / 'data/perception/runtime'
SELECTION = RUNTIME / 'worker-selection.json'


def local_file(value, *, interpreter=False):
    """Resolve proof paths from the workspace, retaining venv Python entrypoints."""
    path = Path(value).expanduser()
    if not path.is_absolute():
        path = ROOT / path
    # Venv bin/python normally symlinks to a system binary. Resolve its parent
    # directories, but keep the entrypoint that selects the isolated environment.
    path = path.parent.resolve(strict=True) / path.name if interpreter else path.resolve(strict=True)
    if not path.is_file() or not path.is_relative_to(ROOT.resolve()) or '\n' in str(path):
        raise ValueError('Selected file must exist inside this workspace')
    return path


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def qualified_worker(qualification, *, expected_digest=None):
    encoded = qualification.read_bytes()
    qualification_digest = hashlib.sha256(encoded).hexdigest()
    if expected_digest is not None and qualification_digest != expected_digest:
        raise ValueError('Worker qualification changed')
    proof = json.loads(encoded)
    if not isinstance(proof, dict) or proof.get('accepted') is not True:
        raise ValueError('Invalid worker qualification')
    python = local_file(proof['python'], interpreter=True)
    config = local_file(proof['config'])
    if (not os.access(python, os.X_OK) or not (python.parent.parent / 'pyvenv.cfg').is_file()
            or proof.get('config_sha256') != digest(config)):
        raise ValueError('Worker qualification does not match selection')
    return python, config, proof, qualification_digest


def load_selection():
    value = json.loads(SELECTION.read_text())
    if (not isinstance(value, dict) or set(value) != {'version', 'python', 'config', 'qualification', 'qualification_sha256'}
            or type(value.get('version')) is not int or value['version'] != 1
            or not isinstance(value.get('qualification_sha256'), str)
            or len(value['qualification_sha256']) != 64
            or any(char not in '0123456789abcdef' for char in value['qualification_sha256'])):
        raise ValueError('Invalid worker selection')
    python = local_file(value['python'], interpreter=True)
    config = local_file(value['config'])
    qualification = local_file(value['qualification'])
    qualified_python, qualified_config, _, _ = qualified_worker(
        qualification, expected_digest=value['qualification_sha256'])
    if (python, config) != (qualified_python, qualified_config):
        raise ValueError('Worker qualification does not match selection')
    return dict(value, python=str(python), config=str(config), qualification=str(qualification))


@contextmanager
def stopped_worker():
    """Serialize with the host manager and exclude worker startup until commit."""
    RUNTIME.mkdir(parents=True, exist_ok=True)
    with (RUNTIME / '.host-control.lock').open('a+b') as control:
        fcntl.flock(control, fcntl.LOCK_EX)
        with (RUNTIME / 'worker.lock').open('a+b') as worker:
            try:
                fcntl.flock(worker, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise ValueError('Stop the worker before changing its selection') from exc
            yield


def write(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, name = tempfile.mkstemp(prefix='.' + path.name, dir=path.parent)
    try:
        with os.fdopen(fd, 'w') as stream:
            json.dump(value, stream, ensure_ascii=False, indent=2)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(name, path)
    finally:
        Path(name).unlink(missing_ok=True)


def backup():
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    folder = RUNTIME / 'pipeline-config-history' / stamp
    for path in (SELECTION, RUNTIME / 'pipeline-profile.json'):
        if path.exists():
            folder.mkdir(parents=True, exist_ok=True)
            (folder / path.name).write_bytes(path.read_bytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['resolve', 'status', 'enable', 'disable'])
    parser.add_argument('--shell-paths', action='store_true')
    parser.add_argument('--qualification', type=Path)
    args = parser.parse_args()
    if args.action == 'disable':
        with stopped_worker():
            backup()
            SELECTION.unlink(missing_ok=True)
            (RUNTIME / 'pipeline-profile.json').unlink(missing_ok=True)
        print(json.dumps(dict(enabled=False, restart_required=True, original_config_preserved=True)))
        return
    if args.action == 'enable':
        if args.qualification is None:
            parser.error('--qualification is required')
        with stopped_worker():
            qualification = local_file(args.qualification)
            python, config, proof, qualification_digest = qualified_worker(qualification)
            sys.path.insert(0, str(ROOT))
            from calibration_system.perception.runtime.pipeline import validate_profile
            profile = validate_profile(proof['pipeline_profile'])
            value = dict(version=1, python=str(python), config=str(config), qualification=str(qualification),
                         qualification_sha256=qualification_digest)
            backup()
            # Producer profile is an independent file and takes effect on GUI
            # reload. Readers understand both transports after worker reload.
            write(RUNTIME / 'pipeline-profile.json', profile)
            write(SELECTION, value)
    else:
        value = load_selection() if SELECTION.exists() else None
    if args.shell_paths:
        print(value['python'] if value else ROOT / '.venv-perception/bin/python')
        print(value['config'] if value else ROOT / 'data/perception/local.json')
    else:
        print(json.dumps(dict(enabled=value is not None, selection=value, restart_required=args.action=='enable'),
                         ensure_ascii=False))


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print('感知运行配置不可用：' + str(exc), file=sys.stderr)
        sys.exit(2)
