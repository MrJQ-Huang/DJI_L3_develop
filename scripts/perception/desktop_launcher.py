"""Retarget the existing main launcher; archive duplicate preview launchers first."""
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[2]
MAIN = 'air-ground-perception-system.desktop'
PREVIEW = 'agps-perception-preview.desktop'


def desktop_dir():
    if os.environ.get('XDG_DESKTOP_DIR'):
        return Path(os.environ['XDG_DESKTOP_DIR']).expanduser().resolve()
    try:
        value = subprocess.check_output(['xdg-user-dir', 'DESKTOP'], text=True).strip()
        if value:
            return Path(value).resolve()
    except (OSError, subprocess.CalledProcessError):
        pass
    return Path.home() / 'Desktop'


def launcher_text(previous):
    # Preserve the original name/comments and explicitly update the approved icon.
    path = str(ROOT / 'scripts/start_perception.sh')
    for char in ('\\', '"', '`', '$'):
        path = path.replace(char, '\\' + char)
    updates = {'Exec': f'/bin/bash "{path}" gui --desktop', 'Path': str(ROOT),
               'Icon': str(ROOT / 'assets/icons/311-lab-badge.png')}
    if not previous:
        previous = ('[Desktop Entry]\nType=Application\nVersion=1.0\n'
                    'Name=空地感知联合调试系统\n'
                    'Comment=十路相机、双激光雷达、联合标定与传感器调试\n'
                    f'Icon={ROOT}/assets/icons/311-lab-badge.png\n'
                    'Terminal=false\nCategories=Development;Engineering;\nStartupNotify=true\n')
    lines = []
    in_entry = False
    for line in previous.splitlines():
        if line.startswith('['):
            if in_entry:
                lines.extend(f'{key}={value}' for key, value in updates.items())
                updates.clear()
            in_entry = line == '[Desktop Entry]'
        key = line.partition('=')[0]
        if in_entry and key in updates:
            line = f'{key}={updates.pop(key)}'
        lines.append(line)
    lines.extend(f'{key}={value}' for key, value in updates.items())
    return '\n'.join(lines) + '\n'


def main():
    desktop = desktop_dir()
    applications = Path(os.environ.get('XDG_DATA_HOME', Path.home() / '.local/share')) / 'applications'
    locations = [('desktop', desktop), ('applications', applications)]
    reference = next((directory / MAIN for _, directory in locations if (directory / MAIN).is_file()), None)
    fallback = reference.read_text() if reference else ''
    changes = []
    for label, directory in locations:
        target = directory / MAIN
        desired = launcher_text(target.read_text() if target.exists() else fallback)
        if not target.exists() or target.read_text() != desired:
            changes.append((label, target, desired))
        preview = directory / PREVIEW
        if preview.exists():
            changes.append((label, preview, None))
    if not changes:
        print('主系统入口已统一；无重复预览图标，无需修改。')
        return
    backups = ROOT / 'data/perception/launcher-backups'
    backups.mkdir(parents=True, exist_ok=True)
    backup = Path(tempfile.mkdtemp(prefix=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ-'), dir=backups))
    records = []
    restore = ['#!/usr/bin/env bash', 'set -euo pipefail']
    # Complete every backup before modifying any launcher.
    for label, target, desired in changes:
        saved = backup / label / target.name
        record = {'target': str(target), 'existed': target.exists(), 'backup': str(saved)}
        if target.exists():
            if target.is_symlink():
                raise SystemExit(f'拒绝替换符号链接入口: {target}')
            saved.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(target, saved)
            record['sha256'] = hashlib.sha256(saved.read_bytes()).hexdigest()
            restore.append(f'cp -p -- {shlex.quote(str(saved))} {shlex.quote(str(target))}')
        else:
            restore.append(f'rm -f -- {shlex.quote(str(target))}')
        records.append(record)
    (backup / 'manifest.json').write_text(json.dumps(records, ensure_ascii=False, indent=2) + '\n')
    (backup / 'restore.sh').write_text('\n'.join(restore) + '\n')
    for _, target, desired in changes:
        if desired is None:
            target.unlink()
        else:
            target.parent.mkdir(parents=True, exist_ok=True)
            fd, name = tempfile.mkstemp(prefix=f'.{target.name}.', dir=target.parent)
            try:
                with os.fdopen(fd, 'w') as stream:
                    stream.write(desired)
                os.chmod(name, 0o755)
                os.replace(name, target)
            finally:
                Path(name).unlink(missing_ok=True)
            if shutil.which('gio'):
                subprocess.run(['gio', 'set', str(target), 'metadata::trusted', 'true'],
                               check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        print(('移除重复入口: ' if desired is None else '主系统入口: ') + str(target))
    print('备份: ' + str(backup))
    print('恢复本次变更: bash ' + shlex.quote(str(backup / 'restore.sh')))


if __name__ == '__main__':
    main()
