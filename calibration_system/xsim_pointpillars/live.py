"""Bounded latest-frame transport from the existing ROS container."""
import json
from pathlib import Path
import struct
import subprocess
from threading import Condition, Thread
import time
import uuid


class LiveSource:
    def __init__(self, container, start_driver, log_path):
        source = Path(__file__).with_name('ros_source.py').read_text()
        # Use exec only on our checked-in helper, never on a device message.
        bootstrap = 'exec(' + repr(compile_source(source)) + ')'
        command = ['docker', 'exec', '-i', '-e', 'OPENBLAS_NUM_THREADS=1', '-w', '/workspace',
                   container, 'bash', '-c',
                   'source /opt/ros/humble/setup.bash && exec python3 -u -c "$1" "$2"',
                   '_', bootstrap, '--start-driver' if start_driver else '--attach']
        self.log = open(log_path, 'w')
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=self.log)
        self.condition = Condition()
        self.latest = None
        self.sequence = 0
        self.error = None
        self.run_id = uuid.uuid4().hex
        self.reader = Thread(target=self._read, daemon=True)
        self.reader.start()

    def _exact(self, n):
        result = bytearray()
        while len(result) < n:
            chunk = self.process.stdout.read(n-len(result))
            if not chunk:
                raise EOFError('ROS source ended; see ros-source.log')
            result.extend(chunk)
        return bytes(result)

    def _read(self):
        try:
            while True:
                size, payload_size = struct.unpack('<QQ', self._exact(16))
                if size > 65536 or payload_size > 64*1024*1024:
                    raise ValueError('Invalid source frame length')
                meta = json.loads(self._exact(size))
                payload = self._exact(payload_size)
                if (meta['identity']['serial'] != 'AT37CB509C33CD54'
                        or meta['frame_id'] != 'at128_lidar'):
                    raise ValueError('Unexpected source sensor/frame identity')
                with self.condition:
                    self.sequence += 1
                    if self.sequence == 1:
                        self.first_received_monotonic = meta.get('received_monotonic')
                    self.last_received_monotonic = meta.get('received_monotonic')
                    self.latest = self.sequence, meta, payload
                    self.condition.notify_all()
        except Exception as exc:
            with self.condition:
                self.error = exc
                self.condition.notify_all()

    def read(self, after=0, timeout=20):
        end = time.monotonic() + timeout
        with self.condition:
            while self.sequence <= after:
                if self.error:
                    raise RuntimeError(str(self.error))
                left = end-time.monotonic()
                if left <= 0:
                    raise TimeoutError('No fresh complete AT128 cloud')
                self.condition.wait(left)
            return self.latest

    def close(self):
        if self.process.poll() is None:
            try:
                self.process.stdin.write(b'stop\n')
                self.process.stdin.flush()
                self.process.stdin.close()
            except BrokenPipeError:
                pass
        try:
            self.process.wait(timeout=12)
        except subprocess.TimeoutExpired as exc:
            raise RuntimeError('ROS helper did not acknowledge stop; inspect container process') from exc
        self.reader.join(timeout=2)
        self.log.close()


def compile_source(source):
    compile(source, 'xsim_ros_source.py', 'exec')
    return source
