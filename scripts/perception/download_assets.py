#!/usr/bin/env python3
"""Fetch pinned official assets atomically, or verify them without networking."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import tempfile
import urllib.request

ROOT = Path(__file__).resolve().parents[2]
MANIFEST = Path(__file__).with_name("assets.json")


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verify-only", action="store_true")
    args = parser.parse_args()
    for item in json.loads(MANIFEST.read_text()):
        target = ROOT / "data/perception" / item["path"]
        if target.is_file() and digest(target) == item["sha256"]:
            print(f"OK {target}")
            continue
        if args.verify_only:
            raise SystemExit(f"Missing/corrupt asset: {target}")
        target.parent.mkdir(parents=True, exist_ok=True)
        fd, temporary = tempfile.mkstemp(prefix=target.name + ".", suffix=".part", dir=target.parent)
        try:
            with os.fdopen(fd, "wb") as output, urllib.request.urlopen(item["url"], timeout=120) as response:
                while chunk := response.read(1024 * 1024):
                    output.write(chunk)
            if digest(Path(temporary)) != item["sha256"]:
                raise RuntimeError(f"SHA-256 mismatch: {item['url']}")
            os.replace(temporary, target)
            print(f"Downloaded and verified {target}")
        finally:
            Path(temporary).unlink(missing_ok=True)


if __name__ == "__main__":
    main()
