"""Reject runtime and binary artifacts outside fixed release source assets."""

import hashlib
import json
from pathlib import Path
import re
import subprocess


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = 'scripts/release_source_assets.json'
MAX_SIZE = 5 * 1024 * 1024
FORBIDDEN_DIRS = {'__pycache__', 'SDK', 'MVS', 'Galaxy', 'build', 'install', 'log', 'logs', '.pytest_cache', '.ssh'}
RUNTIME_SUFFIXES = {'.log', '.pyc', '.db3', '.bag', '.mcap', '.pcd', '.npz', '.npy', '.so', '.a', '.o', '.bin',
                    '.pt', '.onnx', '.engine', '.safetensors'}
RETIRED_PATHS = ('calibration_system/workbench/', 'calibration_system/camera/', 'calibration_system/lidar/', 'tools/')
RETIRED_FILES = {'copy-origins.json', 'manifest.json', 'launch_calibration_workbench.sh',
                 'install_calibration_launcher.sh'}
PRIVATE_KEY = re.compile(rb'(?m)^-----BEGIN [A-Z0-9 ]*PRIVATE KEY-----')


def is_binary(content):
    if b'\x00' in content:
        return True
    try:
        content.decode('utf-8')
    except UnicodeDecodeError:
        return True
    return False


def validate(name, content, legacy):
    path = Path(name)
    if (FORBIDDEN_DIRS.intersection(path.parts) or name.startswith(RETIRED_PATHS) or path.name in RETIRED_FILES
            or len(content) >= MAX_SIZE or content.startswith(b'\x7fELF') or PRIVATE_KEY.search(content)):
        raise SystemExit(name)
    expected = legacy.get(name)
    restricted = (path.suffix.lower() in RUNTIME_SUFFIXES or is_binary(content) or
                  (name.startswith('data/') and name != 'data/README.md') or 'test_resources' in path.parts)
    if (restricted or expected is not None) and expected != hashlib.sha256(content).hexdigest():
        raise SystemExit(name)


def git(*args):
    return subprocess.check_output(['git', *args], cwd=ROOT)


def main():
    legacy = json.loads((ROOT / MANIFEST).read_bytes())
    staged = set(filter(None, git('diff', '--cached', '--name-only', '--diff-filter=ACMR', '-z').decode().split('\0')))
    staged_legacy = json.loads(git('show', ':' + MANIFEST)) if MANIFEST in staged else legacy
    for entry in filter(None, git('ls-files', '--stage', '-z').decode().split('\0')):
        metadata, name = entry.split('\t', 1)
        mode, _, stage = metadata.split()
        actual = ROOT / name
        if mode not in ('100644', '100755') or stage != '0' or not actual.is_file() or actual.is_symlink():
            raise SystemExit(name)
        if actual.stat().st_size >= MAX_SIZE:
            raise SystemExit(name)
        validate(name, actual.read_bytes(), legacy)
        if name in staged:
            validate(name, git('show', ':' + name), staged_legacy)
    print('Release contents: core source/configuration and fixed source assets only')


if __name__ == '__main__':
    main()
