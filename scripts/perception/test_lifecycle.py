#!/usr/bin/env python3
"""Real-process regressions. Uses unique test runtimes, never the GUI runtime."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import unittest
import uuid

from environment_manifest import ROOT
from manage_worker import process_birth

sys.path.insert(0, str(ROOT))


class Lifecycle(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = ROOT / 'data/perception/lifecycle-check' / uuid.uuid4().hex[:10]
        cls.root.mkdir(parents=True)
        print(f'Lifecycle evidence: {cls.root}', flush=True)

    def setUp(self):
        self.directory = self.root / self._testMethodName
        self.directory.mkdir()
        self.runtime = self.directory / 'runtime'
        self.config = self.directory / 'config.json'
        self.config.write_text(json.dumps({'max_age_s': 7, 'conf': .25}))
        self.env = dict(os.environ, PERCEPTION_PYTHON=sys.executable,
                        PERCEPTION_MODEL=str(ROOT / 'data/perception/models/yolov8n.pt'))
        self.calls = []
        self.children = []

    def call(self, action, *extra, expected=0):
        command = ['bash', str(ROOT / 'scripts/perception/start.sh'), action, '--runtime-dir',
                   str(self.runtime), '--config', str(self.config), '--device', 'cpu', *extra]
        completed = subprocess.run(command, env=self.env, cwd=ROOT, text=True, capture_output=True, timeout=60)
        self.calls.append(dict(command=command, code=completed.returncode, stdout=completed.stdout, stderr=completed.stderr))
        self.assertEqual(completed.returncode, expected, self.calls[-1])
        return json.loads(completed.stdout.strip().splitlines()[-1])

    def tearDown(self):
        for child in self.children:
            child.terminate()
            child.wait(timeout=20)
        try:
            self.call('stop')
        finally:
            (self.directory / 'calls.json').write_text(json.dumps(self.calls, indent=2))

    def test_config_mutation_and_option_differences(self):
        first = self.call('start')
        snapshot = Path(first['config_snapshot'])
        self.assertEqual(json.loads(snapshot.read_text())['max_age_s'], 7)
        self.assertEqual(self.call('start')['pid'], first['pid'])
        other = self.directory / 'other.json'
        shutil.copyfile(self.config, other)
        self.assertEqual(self.call('start', '--config', str(other), expected=4)['error'], 'configuration_mismatch')
        for flag, value in [('--device', '0'), ('--max-age-s', '8')]:
            self.assertTrue(self.call('start', flag, value, expected=4)['needs_restart'])
        model = self.directory / 'alternative.pt'
        shutil.copyfile(self.env['PERCEPTION_MODEL'], model)
        self.assertTrue(self.call('start', '--model', str(model), expected=4)['needs_restart'])
        self.config.write_text(json.dumps({'max_age_s': 7, 'conf': .4}))
        changed = self.call('start', expected=4)
        self.assertTrue(any(x['field'] == 'effective_config.conf' for x in changed['changes']))
        self.assertEqual(json.loads(snapshot.read_text())['conf'], .25)
        self.config.write_text('broken JSON')
        self.assertEqual(self.call('start', expected=2)['error'], 'invalid_configuration')
        self.assertEqual(self.call('status')['process']['pid'], first['pid'])
        self.call('stop')
        self.config.write_text(json.dumps({'conf': .4}))
        second = self.call('start')
        self.assertNotEqual(first['pid'], second['pid'])
        self.assertEqual(second['identity']['effective_config']['conf'], .4)

    def test_model_bytes_and_legacy_record(self):
        model = self.directory / 'local.pt'
        shutil.copyfile(self.env['PERCEPTION_MODEL'], model)
        self.config.write_text(json.dumps({'model': str(model)}))
        first = self.call('start')
        self.assertEqual(first['model'], str(model))  # Config model outranks the default env model.
        with model.open('ab') as stream:
            stream.write(b'changed-after-start')
        changed = self.call('start', '--model', str(model), expected=4)
        self.assertTrue(any(x['field'] == 'model_sha256' for x in changed['changes']))
        registry = self.runtime / '.host-worker.json'
        record = json.loads(registry.read_text())
        record.pop('identity')
        registry.write_text(json.dumps(record))
        self.assertEqual(self.call('start', '--model', str(model), expected=4)['error'], 'configuration_unverified')
        self.assertEqual(self.call('status')['process']['pid'], first['pid'])

    def test_unmanaged_and_forged_registry_are_not_signalled(self):
        self.runtime.mkdir()
        command = [sys.executable, '-m', 'calibration_system.perception.cli', 'worker',
                   '--runtime-dir', str(self.runtime), '--device', 'cpu']
        child = subprocess.Popen(command, cwd=ROOT, env=self.env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.children.append(child)
        deadline = time.monotonic() + 10
        while not (self.runtime / 'health.json').exists() and time.monotonic() < deadline:
            time.sleep(.05)
        self.assertTrue((self.runtime / 'health.json').exists())
        self.assertEqual(self.call('start', expected=4)['error'], 'unmanaged_worker')
        self.assertEqual(self.call('stop', expected=4)['error'], 'unmanaged_worker')
        fake = dict(pid=child.pid, birth=process_birth(child.pid), command=command + ['forged'])
        (self.runtime / '.host-worker.json').write_text(json.dumps(fake))
        self.assertEqual(self.call('stop', expected=4)['error'], 'unmanaged_worker')
        self.assertIsNone(child.poll())

    def test_fusion_cli_and_json_reach_real_worker(self):
        session = self.directory / 'session with spaces'
        clouds = self.directory / 'clouds with spaces'
        flags = ['--fusion', '--calibration-session', str(session), '--lidar-runtime-dir', str(clouds)]
        first = self.call('start', *flags)
        effective = json.loads(Path(first['config_snapshot']).read_text())
        self.assertTrue(effective['fusion_enabled'])
        self.assertEqual(effective['calibration_session'], str(session))
        self.assertEqual(effective['lidar_runtime_dir'], str(clouds))
        self.assertIn('--fusion', first['command'])
        self.assertTrue(self.call('status')['health']['fusion_enabled'])
        self.assertEqual(self.call('start', *flags)['pid'], first['pid'])
        self.assertTrue(self.call('start', *flags, '--no-fusion', expected=4)['needs_restart'])
        import cv2
        from calibration_system.perception.runtime.exchange import LatestFrameExchange
        exchange = LatestFrameExchange(self.runtime, max_age_s=7)
        frame = cv2.imread(self.env['PERCEPTION_MODEL'].replace('models/yolov8n.pt', 'examples/bus.jpg'))
        request = exchange.publish(frame, camera='cam1', serial='lifecycle-test', generation='fusion-check', frame_id='0')
        deadline = time.monotonic() + 6.5
        result = None
        while time.monotonic() < deadline:
            result = exchange.read_result(request)
            if result:
                break
            time.sleep(.05)
        self.assertIsNotNone(result)
        self.assertIsNone(result['error'])
        self.assertTrue(result['fusion_error'])  # No calibration is supplied by this lifecycle test.
        self.assertTrue({'person', 'bus'} <= {d['label'] for d in result['detections']})
        self.assertTrue(all(d['distance_m'] is None for d in result['detections']))
        self.call('stop')
        self.config.write_text(json.dumps({'fusion_enabled': True, 'calibration_session': str(session),
                                          'lidar_runtime_dir': str(clouds), 'max_age_s': 6}))
        second = self.call('start')
        self.assertTrue(self.call('status')['health']['fusion_enabled'])
        self.assertEqual(second['identity']['effective_config']['max_age_s'], 6)


if __name__ == '__main__':
    unittest.main(verbosity=2)
