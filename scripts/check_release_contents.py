"""Fail if runtime artifacts or the retired standalone GUI enter the Git tree."""
import hashlib
import json
from pathlib import Path
import re
import subprocess
root = Path(__file__).resolve().parents[1]
# Calibration exports and small vendor test sources shipped on main are immutable release inputs.
legacy = json.loads((root / "scripts/release_source_assets.json").read_text())
files = subprocess.check_output(["git", "ls-files", "-z"], cwd=root).decode().split("\0")
for name in filter(None, files):
    p = Path(name)
    forbidden = {"__pycache__", "SDK", "MVS", "Galaxy", "build", "install", "log", "logs", ".pytest_cache"}
    assert not forbidden.intersection(p.parts), name
    assert p.suffix not in {".log", ".pyc", ".db3", ".bag", ".pcd", ".npz", ".so", ".a", ".o"}, name
    assert not name.startswith(("calibration_system/workbench/", "calibration_system/camera/", "calibration_system/lidar/", "tools/")), name
    assert p.name not in {"copy-origins.json", "manifest.json", "launch_calibration_workbench.sh", "install_calibration_launcher.sh"}, name
    actual = root / name
    assert actual.is_file() and not actual.is_symlink(), name
    assert actual.stat().st_size < 5 * 1024 * 1024, name
    content = actual.read_bytes()
    assert not content.startswith(b"\x7fELF"), name
    assert not re.search(rb"(?m)^-----BEGIN [A-Z0-9 ]*PRIVATE KEY-----", content), name
    if (name.startswith("data/") and name != "data/README.md") or "test_resources" in p.parts:
        assert legacy.get(name) == hashlib.sha256(content).hexdigest(), name
print("Release contents: core source/configuration only")
