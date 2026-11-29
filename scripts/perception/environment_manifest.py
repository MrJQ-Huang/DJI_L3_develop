"""Read the reviewed wheel lock without resolving versions or contacting an index."""
import hashlib
from pathlib import Path
import re
import urllib.parse

ROOT = Path(__file__).resolve().parents[2]


def canonical(name):
    return re.sub(r"[-_.]+", "-", name).lower()


def sha256(path):
    with Path(path).open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def entries():
    result = []
    for filename in ("perception-bootstrap.txt", "perception-cu130.lock.txt"):
        for line in (ROOT / "requirements" / filename).read_text().splitlines():
            if not line or line.startswith(("#", "--")):
                continue
            name, address = line.split(" @ ", 1)
            url, checksum = address.split(" --hash=sha256:", 1)
            wheel = urllib.parse.unquote(Path(urllib.parse.urlsplit(url).path).name)
            if not url.startswith("https://") or not wheel.endswith(".whl") or not re.fullmatch("[0-9a-f]{64}", checksum):
                raise ValueError(f"Invalid locked wheel: {line}")
            result.append(dict(name=canonical(name), version=wheel.split("-")[1], url=url,
                               filename=wheel, sha256=checksum, bootstrap=name == "pip"))
    if len({entry["name"] for entry in result}) != len(result):
        raise ValueError("Duplicate distribution in lock")
    return result
