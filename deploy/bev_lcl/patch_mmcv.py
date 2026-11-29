"""Reproducible build-only compatibility changes to isolated MMCV 2.0.1."""
import argparse
import hashlib
import json
from pathlib import Path


def patch(root):
    path = Path(root) / 'setup.py'
    before = path.read_bytes()
    text = before.decode().replace('-std=c++14', '-std=c++17')
    path.write_text(text)
    return {'path': 'setup.py', 'purpose': 'PyTorch 2.10 requires C++17',
            'before_sha256': hashlib.sha256(before).hexdigest(),
            'after_sha256': hashlib.sha256(path.read_bytes()).hexdigest()}


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('source')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    Path(args.output).write_text(json.dumps(patch(args.source), indent=2))
