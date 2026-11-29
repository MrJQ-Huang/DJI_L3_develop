#!/usr/bin/env python3
"""Record exact installed wheels from pip --report files (no guessed hashes)."""
import argparse
import hashlib
import importlib.metadata
import json
from pathlib import Path
import re
import time
import urllib.parse
import urllib.request

ROOT = Path(__file__).resolve().parents[2]


def canonical(name):
    return re.sub(r"[-_.]+", "-", name).lower()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reports", nargs="+", type=Path)
    parser.add_argument("--output", type=Path, default=ROOT / "requirements/perception-cu130.lock.txt")
    args = parser.parse_args()
    available = {}
    for report in args.reports:
        for entry in json.loads(report.read_text())["install"]:
            available[(canonical(entry["metadata"]["name"]), entry["metadata"]["version"])] = entry
    lines = ["# Linux aarch64 / CPython 3.12 / CUDA 13.0. Generated from real pip installation reports.",
             "# SHA-256 values identify official downloaded wheels; pip bootstrap is pinned separately.",
             "--no-index"]
    distributions = sorted(importlib.metadata.distributions(), key=lambda d: canonical(d.metadata["Name"]))
    for dist in distributions:
        name, version = canonical(dist.metadata["Name"]), dist.version
        if name == "pip":
            continue
        entry = available[(name, version)]
        download = entry["download_info"]
        url = download["url"]
        if not url.startswith("https://") or ".whl" not in url:
            raise ValueError(f"Expected public HTTPS wheel URL, got {url}")
        archive = download["archive_info"]
        sha = archive.get("hashes", {}).get("sha256")
        if not sha and archive.get("hash", "").startswith("sha256="):
            sha = archive["hash"].split("=", 1)[1]
        if not sha:
            # Some download.pytorch.org index entries omit archive hashes.
            # Hash the actual wheel bytes from that exact official report URL.
            for attempt in range(3):
                try:
                    with urllib.request.urlopen(url, timeout=30) as response:
                        content = response.read()
                    break
                except OSError:
                    if attempt == 2:
                        raise
                    time.sleep(1)
            sha = hashlib.sha256(content).hexdigest()
            cache = ROOT / "data/perception/wheels" / urllib.parse.unquote(Path(urllib.parse.urlsplit(url).path).name)
            cache.parent.mkdir(parents=True, exist_ok=True)
            cache.write_bytes(content)
        if not re.fullmatch(r"[0-9a-f]{64}", sha):
            raise ValueError(f"Invalid SHA-256 for {name}")
        lines.extend([f"# {name}=={version}", f"{name} @ {url} --hash=sha256:{sha}"])
    args.output.write_text("\n".join(lines) + "\n")
    print(args.output)


if __name__ == "__main__":
    main()
