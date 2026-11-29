#!/usr/bin/env python3
"""Negative checks confined to a disposable reproduction venv; always restore fixtures."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import tempfile

from environment_manifest import ROOT


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--python', required=True, type=Path)
    args = parser.parse_args()
    prefix = args.python.absolute().parent.parent
    destination = prefix.parent
    if not destination.is_relative_to(ROOT / 'data/perception/deployment-check') or not (destination / '.deployment-test-environment').is_file():
        raise SystemExit('Refusing to mutate anything except a marked disposable reproduction environment')
    python = str(args.python)
    site = Path(subprocess.check_output([python, '-c', 'import sysconfig; print(sysconfig.get_paths()["purelib"])'], text=True).strip())
    metadata = next(site.glob('lap-*.dist-info/METADATA'))
    module = site / 'lap/__init__.py'
    checks = []

    def check(name, expected, quick=True, extra_env=None):
        path = destination / f'negative-{name}.json'
        command = [python, str(ROOT / 'scripts/perception/check_environment.py'), '--output', str(path)]
        if quick:
            command.append('--quick')
        env = os.environ.copy()
        env.update(extra_env or {})
        completed = subprocess.run(command, env=env, capture_output=True, text=True, timeout=120)
        report = json.loads(path.read_text())
        if completed.returncode != 1 or not any(expected in error for error in report['errors']):
            raise AssertionError(f'{name} was not rejected correctly: {completed.returncode}: {report}')
        checks.append({'name': name, 'correctly_rejected': True, 'errors': report['errors']})

    for path, content, name, expected, quick in [
        (metadata, metadata.read_bytes().replace(b'Version: 0.5.12', b'Version: 0.5.11'),
         'version-drift', 'Version drift: lap', True),
        (module, module.read_bytes() + b'\n# disposable integrity negative test\n',
         'file-corruption', 'Installed file hash mismatch: lap', False),
    ]:
        original = path.read_bytes()
        try:
            path.write_bytes(content)
            check(name, expected, quick)
        finally:
            path.write_bytes(original)
        if path.read_bytes() != original:
            raise AssertionError('Restoration failed')
    with tempfile.TemporaryDirectory(dir=destination, prefix='foreign-') as temporary:
        foreign = Path(temporary) / 'site-packages'
        foreign.mkdir()
        check('pythonpath-pollution', 'not isolated', extra_env={'PYTHONPATH': str(foreign)})
    report = {'passed': True, 'restored': True, 'checks': checks}
    (destination / 'negative-checks.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report))


if __name__ == '__main__':
    main()
