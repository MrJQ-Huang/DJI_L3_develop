#!/usr/bin/env python3
"""Build a complete hash-verified wheelhouse; read cache first, download missing bytes."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import shutil
import tempfile
import time
import urllib.request

from environment_manifest import ROOT, entries, sha256


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wheelhouse", type=Path, default=ROOT / "data/perception/wheels")
    parser.add_argument("--read-cache", type=Path, help="Optional read-only pip HTTP cache to reuse")
    parser.add_argument("--offline", action="store_true")
    args = parser.parse_args()
    args.wheelhouse.mkdir(parents=True, exist_ok=True)
    locked = entries()
    missing = {x["sha256"]: x for x in locked if not (args.wheelhouse / x["filename"]).is_file()
               or sha256(args.wheelhouse / x["filename"]) != x["sha256"]}
    if args.read_cache and missing:
        for cached in args.read_cache.rglob("*.body"):
            with cached.open("rb") as stream:
                if stream.read(4) != b"PK\x03\x04":
                    continue
            checksum = sha256(cached)
            if checksum in missing:
                item = missing.pop(checksum)
                shutil.copyfile(cached, args.wheelhouse / item["filename"])
                print(f"Cache verified: {item['name']}", flush=True)
            if not missing:
                break
    if args.offline and missing:
        raise SystemExit("Missing/corrupt locked wheels: " + ", ".join(x["name"] for x in missing.values()))

    def fetch(item):
        target = args.wheelhouse / item["filename"]
        for attempt in range(3):
            fd, temporary = tempfile.mkstemp(prefix=target.name, suffix=".part", dir=args.wheelhouse)
            try:
                print(f"Downloading: {item['name']}", flush=True)
                with os.fdopen(fd, "wb") as output, urllib.request.urlopen(item["url"], timeout=60) as source:
                    shutil.copyfileobj(source, output, length=1024 * 1024)
                if sha256(temporary) != item["sha256"]:
                    raise ValueError(f"SHA-256 mismatch for {item['name']}")
                Path(temporary).chmod(0o644)
                os.replace(temporary, target)
                print(f"Downloaded and verified: {item['name']}", flush=True)
                return
            except OSError:
                if attempt == 2:
                    raise
                time.sleep(1)
            finally:
                Path(temporary).unlink(missing_ok=True)
    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(fetch, missing.values()))
    for item in locked:
        if sha256(args.wheelhouse / item["filename"]) != item["sha256"]:
            raise SystemExit(f"Final verification failed: {item['name']}")
    report = {"verified": len(locked), "wheelhouse": str(args.wheelhouse.resolve()), "wheels": locked}
    (args.wheelhouse / "manifest.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({"verified": len(locked), "wheelhouse": report["wheelhouse"]}))


if __name__ == "__main__":
    main()
