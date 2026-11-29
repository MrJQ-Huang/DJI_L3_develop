#!/usr/bin/env python3
"""Host orchestration for pinned GUI preparation; never touches the original agps container."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time
import urllib.request

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
DATA = ROOT / 'data/perception/gui'


def font_deb(manifest):
    item = manifest['font_deb']
    target = DATA / item['filename']
    if target.is_file() and hashlib.sha256(target.read_bytes()).hexdigest() == item['sha256']:
        return target
    for attempt in range(3):
        fd, temporary = tempfile.mkstemp(dir=DATA, suffix='.deb.part')
        try:
            with os.fdopen(fd, 'wb') as output, urllib.request.urlopen(item['url'], timeout=60) as source:
                shutil.copyfileobj(source, output, length=1024 * 1024)
            if hashlib.sha256(Path(temporary).read_bytes()).hexdigest() != item['sha256']:
                raise ValueError('Official font .deb SHA-256 mismatch')
            Path(temporary).chmod(0o644)
            os.replace(temporary, target)
            return target
        except OSError:
            if attempt == 2:
                raise
            time.sleep(1)
        finally:
            Path(temporary).unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--check', action='store_true', help='Default: read-only package/glyph check, with an offscreen PNG artifact')
    mode.add_argument('--install', action='store_true', help='Prepare the pinned font and mounted MVS library cache in the new UI container')
    mode.add_argument('--build', action='store_true', help='Build a separate local image; do not create or replace containers')
    parser.add_argument('--container', default='agps-perception-ui')
    parser.add_argument('--image', default='agps-perception-ui:perception-env-v1')
    args = parser.parse_args()
    DATA.mkdir(parents=True, exist_ok=True)
    manifest = json.loads((HERE / 'gui-dependencies.json').read_text())
    if args.build:
        if args.image in {'agps', 'agps:latest', manifest['base_image_tag'], manifest['base_image']}:
            parser.error('Refusing to overwrite the base image tag')
        base = json.loads(subprocess.check_output(['docker', 'image', 'inspect', manifest['base_image_tag']], text=True))[0]
        if manifest['base_image'] not in base.get('RepoDigests', []) or base['Id'] != manifest['base_image_id']:
            raise SystemExit('Pinned base image digest is not present locally; load the approved base image first')
        deb = font_deb(manifest)
        context = DATA / 'build-context'
        context.mkdir(exist_ok=True)
        for name in ('gui_environment.py', 'gui-dependencies.json'):
            shutil.copyfile(HERE / name, context / name)
        shutil.copyfile(HERE / 'Dockerfile.gui', context / 'Dockerfile')
        shutil.copyfile(deb, context / 'fonts.deb')
        subprocess.run(['docker', 'build', '--pull=false', '--network=none',
                        '--build-arg', 'GUI_BASE_IMAGE=' + manifest['base_image_tag'],
                        '-t', args.image, str(context)], check=True)
        image = json.loads(subprocess.check_output(['docker', 'image', 'inspect', args.image], text=True))[0]
        report = {'image': args.image, 'image_id': image['Id'], 'base_image': manifest['base_image'],
                  'font_deb_sha256': manifest['font_deb']['sha256'], 'build_network': 'none', 'container_changes': False}
        (DATA / 'build-report.json').write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps(report))
        return 0
    if not args.container.startswith('agps-perception-ui') or args.container == 'agps':
        parser.error('Only a dedicated agps-perception-ui container may be prepared; original agps is forbidden')
    container = json.loads(subprocess.check_output(['docker', 'inspect', args.container], text=True))[0]
    if not container['State']['Running']:
        raise SystemExit('UI container is not running; its creator is scripts/launch_perception_gui.sh')
    mounted = next((m['Source'] for m in container['Mounts'] if m['Destination'] == '/workspace'), None)
    if mounted != str(ROOT):
        raise SystemExit('Refusing a UI container mounted to another workspace')
    command = ['docker', 'exec', '--user', '0', '-e', 'QT_QPA_PLATFORM=offscreen', '-e', 'QT_OPENGL=software',
               '-e', 'LIBGL_ALWAYS_SOFTWARE=1', '-e', 'DISPLAY=', '-e', 'PYTHONPATH=', '-e', 'PYTHONHOME=',
               args.container, '/usr/bin/python3', '/workspace/scripts/perception/gui_environment.py',
               '--require-mvs',
               '--output', '/workspace/data/perception/gui/check.json',
               '--render', '/workspace/data/perception/gui/font-probe.png']
    if args.install:
        deb = font_deb(manifest)
        command.extend(['--install', '--font-deb', '/workspace/' + str(deb.relative_to(ROOT))])
    return subprocess.run(command, check=False).returncode


if __name__ == '__main__':
    raise SystemExit(main())
