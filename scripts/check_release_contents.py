"""Fail if runtime artifacts or the retired standalone GUI enter the Git tree."""
from pathlib import Path
import subprocess
root = Path(__file__).resolve().parents[1]
files = subprocess.check_output(["git", "ls-files", "-z"], cwd=root).decode().split("\0")
for name in filter(None, files):
    p = Path(name)
    forbidden = {"__pycache__", "SDK", "MVS", "Galaxy", "build", "install", "log", "logs", ".pytest_cache", "test_resources"}
    assert not forbidden.intersection(p.parts), name
    assert p.suffix not in {".log", ".pyc", ".db3", ".bag", ".pcd", ".npz", ".so", ".a", ".o"}, name
    assert not name.startswith(("calibration_system/workbench/", "calibration_system/camera/", "calibration_system/lidar/", "tools/")), name
    assert not name.startswith("data/") or name == "data/README.md", name
    assert p.name not in {"copy-origins.json", "manifest.json", "launch_calibration_workbench.sh", "install_calibration_launcher.sh"}, name
    actual = root / name
    assert actual.is_file() and not actual.is_symlink(), name
    assert not actual.read_bytes().startswith(b"\x7fELF"), name
    assert actual.stat().st_size < 5 * 1024 * 1024, name
print("Release contents: core source/configuration only")
