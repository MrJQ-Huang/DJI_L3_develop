"""Non-blocking host subprocess controllers for vehicle XSIM, LiDAR relay and YOLO worker."""

import json
import os
from pathlib import Path
import subprocess
import threading
import time


ROOT = Path(__file__).resolve().parents[2]
FALLBACK_XSIM_BASE = Path('/home/agpc/Desktop/agps-perception-v1/data/xsim_pointpillars')


def _read_json(path):
    try:
        data = json.loads(Path(path).read_text())
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def resolve_xsim_base():
    override = os.environ.get('XSIM_BASE_DIR')
    if override and Path(override).is_dir():
        return Path(override).resolve()
    local = ROOT / 'data/xsim_pointpillars'
    if (local / 'environment/bin/python').is_file():
        return local.resolve()
    if (FALLBACK_XSIM_BASE / 'environment/bin/python').is_file():
        return FALLBACK_XSIM_BASE.resolve()
    return local


class XsimLiveService:
    """Manage headless XSIM PointPillars inference in an isolated child interpreter."""

    def __init__(self, runtime_dir, container='agps'):
        self.runtime_dir = Path(runtime_dir)
        self.container = container
        self._lock = threading.Lock()
        self._process = None
        self._last_error = ''
        self._xmax = 28.0
        self._ymax = 15.0

    @property
    def output_path(self):
        return self.runtime_dir / 'xsim_live.json'

    @property
    def active(self):
        with self._lock:
            return self._process is not None and self._process.poll() is None

    def start(self, xmax=28.0, ymax=15.0, precision=None):
        with self._lock:
            self._xmax = float(xmax)
            self._ymax = float(ymax)
            if self._process is not None and self._process.poll() is None:
                self._send_bounds_locked()
                return True
            base = resolve_xsim_base()
            python_bin = Path(os.environ.get('XSIM_PYTHON', str(base / 'environment/bin/python')))
            if not python_bin.is_file():
                self._last_error = f'未找到 XSIM Python 环境: {python_bin}'
                return False
            self.runtime_dir.mkdir(parents=True, exist_ok=True)
            log_file = (self.runtime_dir / 'xsim_worker.log').open('ab', buffering=0)
            env = os.environ.copy()
            env.update(
                CUMM_CUDA_VERSION='',
                CUMM_DISABLE_JIT='1',
                SPCONV_DISABLE_JIT='1',
                OPENBLAS_NUM_THREADS='1',
                OMP_NUM_THREADS='4',
                PYTHONUNBUFFERED='1',
                PYTHONPATH=str(ROOT) + (os.pathsep + env['PYTHONPATH'] if env.get('PYTHONPATH') else ''),
            )
            cmd = [
                str(python_bin), '-m', 'calibration_system.xsim_pointpillars.headless_live',
                '--output', str(self.output_path),
                '--container', self.container,
                '--base', str(base),
                '--xmax', str(self._xmax),
                '--ymax', str(self._ymax),
                '--log', str(self.runtime_dir / 'xsim_ros_source.log'),
            ]
            if precision:
                cmd.extend(['--precision', precision])
            try:
                self._process = subprocess.Popen(
                    cmd, cwd=str(ROOT), env=env, stdin=subprocess.PIPE,
                    stdout=log_file, stderr=subprocess.STDOUT, text=True,
                )
                self._last_error = ''
            except OSError as exc:
                self._last_error = str(exc)
                self._process = None
                return False
            finally:
                log_file.close()
            return True

    def _send_bounds_locked(self):
        if self._process is not None and self._process.poll() is None and self._process.stdin:
            payload = json.dumps({'bounds': [0.0, -abs(self._ymax), max(4.0, self._xmax), abs(self._ymax)]})
            try:
                self._process.stdin.write(payload + '\n')
                self._process.stdin.flush()
            except OSError:
                pass

    def set_range(self, xmax, ymax=None):
        with self._lock:
            self._xmax = float(xmax)
            self._ymax = float(ymax) if ymax is not None else round(max(6.0, float(xmax) * 0.55), 1)
            self._send_bounds_locked()

    def stop(self, timeout=6.0):
        with self._lock:
            proc = self._process
            self._process = None
        if proc is not None and proc.poll() is None:
            try:
                if proc.stdin:
                    proc.stdin.write('stop\n')
                    proc.stdin.flush()
                    proc.stdin.close()
            except OSError:
                pass
            try:
                proc.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                proc.terminate()
                try:
                    proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=1.0)
        try:
            if self.output_path.is_file():
                self.output_path.unlink(missing_ok=True)
        except OSError:
            pass

    def status_summary(self):
        running = self.active
        data = _read_json(self.output_path)
        state = data.get('state')
        if not running:
            if state == 'failed' and data.get('error'):
                return False, f"XSIM异常: {data['error'][:60]}"
            if self._last_error:
                return False, f"XSIM未启动: {self._last_error[:60]}"
            return False, 'XSIM未开启'
        if state == 'starting':
            return True, 'XSIM加载模型…'
        if state == 'waiting_cloud':
            return True, 'XSIM等待AT128点云…'
        if state == 'running':
            hz = (data.get('timings') or {}).get('inference_hz')
            boxes = len(data.get('pred_boxes') or ())
            rate = f'{hz:.1f}Hz' if isinstance(hz, (int, float)) else '运行中'
            return True, f'XSIM {rate}({boxes}框)'
        return True, 'XSIM启动中…'


class BackgroundShellTask:
    """Run lidar.sh or perception/start.sh off the Qt GUI thread."""

    def __init__(self):
        self._lock = threading.Lock()
        self._busy = False
        self.last_message = ''

    @property
    def busy(self):
        with self._lock:
            return self._busy

    def run_async(self, args, description, on_done=None, timeout=30.0):
        with self._lock:
            if self._busy:
                return False
            self._busy = True
            self.last_message = description

        def _worker():
            ok = False
            msg = ''
            try:
                completed = subprocess.run(
                    args, cwd=str(ROOT), capture_output=True, text=True, timeout=timeout,
                )
                ok = completed.returncode == 0
                out = (completed.stderr or completed.stdout or '').strip().splitlines()
                msg = out[-1][:140] if out else ('完成' if ok else f'退出码 {completed.returncode}')
            except Exception as exc:
                msg = str(exc)[:140]
            finally:
                with self._lock:
                    self._busy = False
                    self.last_message = '' if ok else msg
                if callable(on_done):
                    on_done(ok, msg)

        threading.Thread(target=_worker, name='AirGround helper', daemon=True).start()
        return True
