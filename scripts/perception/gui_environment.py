#!/usr/bin/env python3
"""Container-only GUI dependency/font check. No workbench, ROS import or sensor access."""
import argparse
import hashlib
import importlib
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
import tempfile


def package_version(name):
    result = subprocess.run(['dpkg-query', '-W', '-f=${db:Status-Status}\t${Version}', name],
                            text=True, capture_output=True)
    parts = result.stdout.split('\t')
    return parts[1] if result.returncode == 0 and len(parts) == 2 and parts[0] == 'installed' else None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, default=Path(__file__).with_name('gui-dependencies.json'))
    parser.add_argument('--install', action='store_true')
    parser.add_argument('--font-deb', type=Path)
    parser.add_argument('--require-mvs', action='store_true', help='Validate mounted camera SDK libraries without opening any camera')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--render', type=Path)
    args = parser.parse_args()
    if args.install and not Path('/.dockerenv').exists() and os.environ.get('PERCEPTION_GUI_IMAGE_BUILD') != '1':
        raise SystemExit('Font installation is restricted to the dedicated GUI container/image build')
    manifest = json.loads(args.manifest.read_text())
    os_release = dict(line.split('=', 1) for line in Path('/etc/os-release').read_text().splitlines() if '=' in line)
    if os_release.get('VERSION_ID', '').strip('"') != manifest['ubuntu'] or platform.machine() != manifest['architecture']:
        raise SystemExit('GUI preparation requires the pinned Ubuntu 22.04 aarch64 container')
    errors = []
    versions = {name: package_version(name) for name in manifest['packages']}
    base_errors = [f'{name}: expected {version}, got {versions[name]}' for name, version in manifest['packages'].items()
                   if name != 'fonts-noto-cjk' and versions[name] != version]
    mvs_library = Path(os.environ.get('MVS_ROOT', '/opt/MVS')) / 'lib/aarch64'
    if args.install:
        if os.geteuid() != 0 or base_errors:
            raise SystemExit('GUI preparation requires container root and matching base packages: ' + '; '.join(base_errors))
        busy = []
        for path in Path('/proc').glob('[0-9]*/comm'):
            try:
                if path.read_text().strip() in {'apt', 'apt-get', 'dpkg'}:
                    busy.append(path.parent.name)
            except OSError:
                pass
        if busy:
            print(json.dumps({'error': 'package_manager_busy', 'pids': busy}))
            return 4
        if mvs_library.is_dir():
            # ldconfig -X updates this container's cache without touching read-only SDK symlinks.
            Path('/etc/ld.so.conf.d/zz-perception-mvs.conf').write_text(str(mvs_library) + '\n')
            subprocess.run(['ldconfig', '-X'], check=True)
    if args.install and versions['fonts-noto-cjk'] != manifest['packages']['fonts-noto-cjk']:
        if os.geteuid() != 0 or base_errors:
            raise SystemExit('Font-only install requires container root and matching base packages: ' + '; '.join(base_errors))
        if not args.font_deb or not args.font_deb.is_file():
            raise SystemExit('The pinned local font .deb is required')
        checksum = hashlib.sha256(args.font_deb.read_bytes()).hexdigest()
        if checksum != manifest['font_deb']['sha256']:
            raise SystemExit('Font .deb SHA-256 mismatch; refusing installation')
        subprocess.run(['dpkg', '-i', str(args.font_deb)], check=True)
        subprocess.run(['fc-cache', '-f'], check=True)
        versions['fonts-noto-cjk'] = package_version('fonts-noto-cjk')
    errors.extend(base_errors)
    if versions['fonts-noto-cjk'] != manifest['packages']['fonts-noto-cjk']:
        errors.append('fonts-noto-cjk missing or wrong version')
    if f'{sys.version_info.major}.{sys.version_info.minor}' != manifest['python']:
        errors.append('Expected GUI Python 3.10, not the host perception venv')
    imports = {}
    for name in ('numpy', 'cv2', 'scipy', 'PIL', 'PyQt5.QtCore', 'PyQt5.QtGui', 'PyQt5.QtWidgets'):
        try:
            module = importlib.import_module(name)
            imports[name] = {'path': module.__file__, 'version': getattr(module, '__version__', None)}
        except Exception as exc:
            errors.append(f'{name}: {type(exc).__name__}: {exc}')
    match = subprocess.run(['fc-match', ':lang=zh-cn', '-f', '%{family}\n%{file}\n'], text=True, capture_output=True)
    report = dict(python=sys.executable, python_version=platform.python_version(), packages=versions,
                  imports=imports, fontconfig_match=match.stdout.strip(), mode='offscreen-software', errors=errors)
    report['mvs'] = {'required': args.require_mvs, 'library_dir': str(mvs_library),
                     'sdk_mounted': mvs_library.is_dir(), 'camera_opened': False}
    if args.require_mvs or mvs_library.is_dir():
        # A fresh process verifies the loader's real startup state. Merely changing
        # os.environ['LD_LIBRARY_PATH'] after Python starts does not prove dlopen works.
        code = ('import ctypes,json; names=["libMvCameraControl.so","libMVGigEVisionSDK.so","libFormatConversion.so"]; '
                'handles=[ctypes.CDLL(name) for name in names]; '
                'print(json.dumps({"loaded":names,"sdk_version":hex(handles[0].MV_CC_GetSDKVersion())}))')
        probe = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True)
        report['mvs'].update(loader_exit_code=probe.returncode, loader_stdout=probe.stdout.strip(), loader_stderr=probe.stderr.strip())
        if probe.returncode:
            errors.append('MVS SDK dynamic loader failed; camera buffers may arrive but RGB conversion fails (MV_E_LOAD_LIBRARY 0x8000000c). Run prepare_gui.sh --install.')
    if not any(error.startswith('PyQt5') for error in errors):
        # Only a software QImage is painted; no app/workbench/window is created.
        os.environ.update(QT_QPA_PLATFORM='offscreen', QT_OPENGL='software', LIBGL_ALWAYS_SOFTWARE='1')
        os.environ.pop('DISPLAY', None)
        with tempfile.TemporaryDirectory(prefix='perception-font-') as runtime:
            os.environ['XDG_RUNTIME_DIR'] = runtime
            from PyQt5.QtCore import QT_VERSION_STR, PYQT_VERSION_STR
            from PyQt5.QtGui import QFont, QFontDatabase, QGuiApplication, QImage, QPainter, QRawFont, QColor
            app = QGuiApplication([])
            font = QFont(manifest['font_family'], 20)
            font.setPixelSize(26)
            raw = QRawFont.fromFont(font)
            text = manifest['sample_text']
            glyphs = raw.glyphIndexesForString(text)
            missing = [char for char, glyph in zip(text, glyphs) if not char.isspace() and glyph == 0]
            report.update(qt_version=QT_VERSION_STR, pyqt_version=PYQT_VERSION_STR,
                          requested_family=manifest['font_family'], resolved_family=raw.familyName(),
                          missing_glyphs=missing, glyph_count=len(glyphs))
            if manifest['font_family'] not in QFontDatabase().families():
                errors.append('Requested Chinese font family is not registered in Qt')
            if not raw.isValid() or missing or len(glyphs) != len(text):
                errors.append('Chinese glyph coverage failed; rendered boxes/tofu are not accepted')
            if args.render:
                args.render.parent.mkdir(parents=True, exist_ok=True)
                canvas = QImage(1000, 150, QImage.Format_RGB32)
                canvas.fill(QColor('#F4F8FD'))
                painter = QPainter(canvas)
                painter.setFont(font)
                painter.setPen(QColor('#171B24'))
                painter.drawText(24, 55, '空地感知联合调试系统  相机  雷达  标定')
                painter.drawText(24, 110, '行人  公交车  距离未知（无点云）  启动  停止')
                painter.end()
                if not canvas.save(str(args.render)):
                    errors.append('Cannot write font probe PNG')
                report['render'] = str(args.render)
            app.quit()
    report['passed'] = not errors
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
