#!/usr/bin/env bash
# Optional native Qt dependency; inference environment and model stay unchanged.
set -euo pipefail
task_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
if ! /usr/bin/python3 -c 'from PyQt5 import QtCore' 2>/dev/null; then
    sudo apt-get install -y python3-pyqt5
fi
"$task_root/data/xsim_pointpillars/environment/bin/python" - "$task_root" <<'PY'
from pathlib import Path
import sys
root = Path(sys.argv[1])
site = root/'data/xsim_pointpillars/environment/lib/python3.12/site-packages'
(site/'system_qt_readonly.pth').unlink(missing_ok=True)
(site/'zz_system_qt_readonly.pth').unlink(missing_ok=True)
# Expose only Qt: adding all apt packages can shadow NumPy or mpl_toolkits.
binding = site/'PyQt5'
target = Path('/usr/lib/python3/dist-packages/PyQt5')
if not binding.exists():
    binding.symlink_to(target, target_is_directory=True)
elif binding.resolve() != target:
    raise SystemExit(f'Existing Qt binding is not managed by this installer: {binding}')
desktop = Path.home()/'Desktop/XSIM 实时点云检测.desktop'
desktop.write_text('[Desktop Entry]\nType=Application\nName=XSIM 实时点云检测\n'
    'Comment=AT128 PointPillars FP32 实时点云与检测框\n'
    f'Exec=bash "{root}/scripts/run_xsim_pointpillars.sh" gui\n'
    f'Path={root}\nIcon=applications-science\nTerminal=false\nCategories=Science;\nStartupNotify=true\n')
desktop.chmod(0o755)
print(desktop)
PY
gio set "$HOME/Desktop/XSIM 实时点云检测.desktop" metadata::trusted true 2>/dev/null || true
