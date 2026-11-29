"""Exercise the allowlist and rejection rules in a disposable Git index."""

import hashlib
import json
from pathlib import Path
import subprocess
import sys

import pytest


ROOT = Path(__file__).resolve().parents[1]
CHECKER = Path('scripts/check_release_contents.py')
MANIFEST = Path('scripts/release_source_assets.json')


@pytest.fixture
def release_repo(tmp_path):
    subprocess.run(['git', 'init', '-q'], cwd=tmp_path, check=True)
    (tmp_path / CHECKER).parent.mkdir()
    (tmp_path / CHECKER).write_bytes((ROOT / CHECKER).read_bytes())
    return tmp_path


def stage(repo, files):
    for name, content in files.items():
        path = repo / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(content)
    subprocess.run(['git', 'add', '--', *map(str, files)], cwd=repo, check=True)


def check(repo):
    return subprocess.run([sys.executable, str(repo / CHECKER)], cwd=repo, capture_output=True, text=True)


def test_restored_samples_are_tracked_and_match_fixed_hashes():
    approved = json.loads((ROOT / MANIFEST).read_bytes())
    names = {'1708578204.db3', '1708578209.db3', 'ascii_xyz.pcd', 'binary_xyz_pcl.pcd'}
    paths = [path for path in approved if Path(path).name in names]
    assert {Path(path).name for path in paths} == names
    subprocess.run(['git', 'ls-files', '--error-unmatch', '--', *paths], cwd=ROOT, check=True,
                   stdout=subprocess.DEVNULL)
    for path in paths:
        assert hashlib.sha256((ROOT / path).read_bytes()).hexdigest() == approved[path]


def test_hash_exception_only_allows_exact_content_and_path(release_repo):
    path = 'vendor/test_resources/sample.db3'
    sample = b'SQLite format 3\x00published fixture'
    manifest = {path: hashlib.sha256(sample).hexdigest()}
    stage(release_repo, {path: sample, MANIFEST: json.dumps(manifest).encode()})
    assert check(release_repo).returncode == 0
    (release_repo / path).write_bytes(sample + b'x')
    result = check(release_repo)
    assert result.returncode != 0 and path in result.stderr


@pytest.mark.parametrize(('path', 'content'), [
    ('vendor/test_resources/new.pcd', b'text PCD'),
    ('recordings/new.log', b'text log'),
    ('assets/new.dat', b'new binary\x00data'),
    ('secret.txt', b'-----BEGIN OPENSSH PRIVATE KEY-----\n'),
    ('data/new.json', b'{}'),
])
def test_new_artifacts_are_rejected(release_repo, path, content):
    stage(release_repo, {path: content, MANIFEST: b'{}'})
    result = check(release_repo)
    assert result.returncode != 0 and path in result.stderr


def test_staged_binary_cannot_be_hidden_by_clean_working_tree(release_repo):
    path = 'assets/new.dat'
    stage(release_repo, {path: b'new binary\x00data', MANIFEST: b'{}'})
    (release_repo / path).write_text('clean worktree text')
    result = check(release_repo)
    assert result.returncode != 0 and path in result.stderr
