"""Independent BEV container lifecycle; no Docker socket in the GUI container."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from calibration_system.perception.runtime.exchange import atomic_json, read_json

NAME = 'agps-bev-lcl'
IMAGE = 'agps-bev-lcl:runtime-20261105'
ACCELERATED_IMAGE = 'agps-bev-lcl:trt-fp32-phase2-20261106'
CONFIG = '/workspace/deploy/bev_lcl/configs/front_lcl.json'


def runtime_image():
    """Select the independent accelerator image only for an explicit engine.

    The established Torch image remains the default and rollback target. Image
    names are fixed here, never accepted from arbitrary configuration input.
    """
    config = read_json(ROOT / 'deploy/bev_lcl/configs/front_lcl.json')
    if isinstance(config, dict) and config.get('image_engine_manifest'):
        return ACCELERATED_IMAGE
    return IMAGE


def profile_mounts():
    """Calibration proofs need decoder bytes, not another system's SDK mount.

    Preserve the existing symlink's container path while mounting independently
    copied, hash-checked profile files there. No external original is read at run time.
    """
    manifest = ROOT / 'data/bev/calibration_assets/mounts.json'
    if not manifest.exists():
        return []
    info = json.loads(manifest.read_text())
    if info.get('version') != 1:
        raise RuntimeError('校正文件副本清单版本无效')
    for item in info['files']:
        path = (ROOT / item['copy']).resolve()
        if (not path.is_relative_to(ROOT / 'data/bev/calibration_assets')
                or hashlib.sha256(path.read_bytes()).hexdigest() != item['sha256']):
            raise RuntimeError('独立校正文件副本哈希不匹配')
    result = []
    for item in info['mounts']:
        source = (ROOT / item['source']).resolve()
        destination = Path(item['destination'])
        if (not source.is_relative_to(ROOT / 'data/bev/calibration_assets')
                or not destination.is_absolute() or destination.name != 'SDK'):
            raise RuntimeError('校正文件挂载位置无效')
        result.append((str(source), str(destination)))
    return result


def docker(*args, check=True):
    return subprocess.run(['docker', *args], text=True, stdout=subprocess.PIPE,
                          stderr=subprocess.PIPE, check=check, timeout=45)


def inspect_owned():
    result = docker('inspect', NAME, check=False)
    if result.returncode:
        return None
    info = json.loads(result.stdout)[0]
    mounts = {item['Destination']: item['Source'] for item in info['Mounts']}
    if (info['Config'].get('Labels', {}).get('org.agps.service') != 'bev-lcl'
            or Path(mounts.get('/workspace', '/')).resolve() != ROOT):
        raise RuntimeError('拒绝操作其他工程或未受管理的同名 BEV 容器')
    expected = json.loads(docker('image', 'inspect', runtime_image()).stdout)[0]
    bindings = {item['Destination']: item for item in info['Mounts'] if item['Type'] == 'bind'}
    host = info['HostConfig']
    profiles = dict((target, source) for source, target in profile_mounts())
    command = ['python', 'scripts/bev/worker.py', '--config', CONFIG]
    if (info['Image'] != expected['Id'] or info['Config'].get('Cmd') != command
            or info['Config'].get('User') != f'{os.getuid()}:{os.getgid()}'
            or info['Config'].get('Entrypoint') != expected['Config'].get('Entrypoint')
            or set(bindings) != {'/workspace', '/workspace/data/bev/runtime', *profiles}
            or bindings['/workspace'].get('RW') is not False
            or bindings['/workspace/data/bev/runtime'].get('RW') is not True
            or Path(bindings['/workspace/data/bev/runtime']['Source']).resolve() != ROOT / 'data/bev/runtime'
            or any(bindings[target].get('RW') is not False or
                   str(Path(bindings[target]['Source']).resolve()) != source for target, source in profiles.items())
            or host.get('NetworkMode') != 'none' or host.get('ReadonlyRootfs') is not True
            or host.get('Privileged') or host.get('CapAdd')
            or 'ALL' not in (host.get('CapDrop') or [])
            or not any(opt in ('no-new-privileges', 'no-new-privileges=true') for opt in host.get('SecurityOpt', []))):
        raise RuntimeError('BEV 受管容器的镜像、用户、命令或隔离配置与当前部署不一致')
    return info


def heartbeat(runtime, *, since=None):
    status = read_json(runtime / 'status.json') or {}
    age = time.monotonic() - status.get('published_monotonic', -1e20)
    if (status.get('schema') == 'bev-status' and status.get('version') == 1
            and 0 <= age < 8 and status.get('state') != 'stopped'
            and (since is None or status['published_monotonic'] >= since)):
        return status
    return None


def up(runtime):
    if Path('/.dockerenv').exists():
        raise RuntimeError('BEV 容器由原桌面启动器在宿主机创建；GUI 不持有 Docker 权限')
    if runtime != ROOT / 'data/bev/runtime':
        raise RuntimeError('宿主机服务仅挂载当前工程默认 BEV 目录')
    info = inspect_owned()
    if not info or not info['State']['Running']:
        # A new process must start idle even after an unclean GUI exit. Remove
        # old heartbeats before starting so they cannot acknowledge this run.
        control = read_json(runtime / 'control.json') or dict(version=1, mode='L', source='live', revision=0)
        control['enabled'] = False
        atomic_json(runtime / 'control.json', control)
        for name in ('status.json', 'result.json'):
            (runtime / name).unlink(missing_ok=True)
    if info:
        if not info['State']['Running']:
            docker('start', NAME)
    else:
        assets = [arg for source, target in profile_mounts() for arg in ('-v', source + ':' + target + ':ro')]
        docker('run', '-d', '--name', NAME, '--init', '--runtime=nvidia', '--gpus', 'all',
               '--user', f'{os.getuid()}:{os.getgid()}',
               '--network=none', '--read-only', '--tmpfs', '/tmp:rw,nosuid,nodev,size=512m',
               '--cap-drop=ALL', '--security-opt=no-new-privileges', '--shm-size=2g',
               '--label', 'org.agps.service=bev-lcl',
               '-e', 'NVIDIA_DRIVER_CAPABILITIES=compute,utility',
               '-e', ('PYTHONPATH=/workspace:/opt/bev-trt/python'
                      if runtime_image() == ACCELERATED_IMAGE else 'PYTHONPATH=/workspace'),
               '-e', 'XDG_CACHE_HOME=/tmp/cache', '-e', 'CUDA_CACHE_PATH=/tmp/cuda',
               '-e', 'NUMBA_CACHE_DIR=/tmp/numba',
               '-e', 'MPLCONFIGDIR=/tmp/matplotlib',
               '-v', str(ROOT) + ':/workspace:ro',
               '-v', str(runtime) + ':/workspace/data/bev/runtime:rw',
               *assets, runtime_image(), 'python', 'scripts/bev/worker.py', '--config', CONFIG)
    return True


def wait_disabled(runtime, since, control, timeout=25.):
    """A written stop intent is not an acknowledgement of released GPU work."""
    if not (runtime / 'status.json').exists():
        return True  # No worker was ever initialized (e.g. unavailable image).
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        status = read_json(runtime / 'status.json') or {}
        if (status.get('schema') == 'bev-status' and status.get('version') == 1
                and status.get('state') in ('disabled', 'stopped')
                and status.get('published_monotonic', -1) >= since
                and status.get('models_loaded') == []
                and status.get('enabled') is False
                and all(status.get('control', {}).get(k) == v for k, v in control.items())):
            return True
        time.sleep(.05)
    raise RuntimeError('BEV 未确认停止或模型仍在释放；暂不切换到另一检测方案')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['up', 'start', 'stop', 'status', 'down'])
    args = parser.parse_args(argv)
    runtime = Path(os.environ.get('BEV_RUNTIME', ROOT / 'data/bev/runtime')).resolve()
    if not runtime.is_relative_to(ROOT):
        raise RuntimeError('BEV_RUNTIME 必须位于当前工程')
    if args.action in ('up', 'down') and runtime != ROOT / 'data/bev/runtime':
        raise RuntimeError('容器启动/停止不支持其他 BEV_RUNTIME；不会修改该目录或默认容器')
    if args.action == 'down' and Path('/.dockerenv').exists():
        raise RuntimeError('请在宿主机停止服务容器')
    runtime.mkdir(parents=True, exist_ok=True)
    with (runtime / 'manager.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        control = read_json(runtime / 'control.json') or dict(
            version=1, enabled=False, mode='L', source='live', revision=0)
        if args.action in ('stop', 'down'):
            control['enabled'] = False
            requested_at = time.monotonic()
            atomic_json(runtime / 'control.json', control)
            if args.action == 'down':
                info = inspect_owned()
                if info and info['State']['Running']:
                    docker('stop', '--time', '20', NAME)
            else:
                wait_disabled(runtime, requested_at, control)
            print(json.dumps({'enabled': False}, ensure_ascii=False))
            return 0
        if args.action in ('up', 'start'):
            requested_at = time.monotonic()
            if not (runtime / 'control.json').exists():
                atomic_json(runtime / 'control.json', control)
            if not Path('/.dockerenv').exists():
                up(runtime)
            elif args.action == 'up':
                raise RuntimeError('请通过原桌面入口启动 BEV 服务')
            deadline = time.monotonic() + 8
            while not heartbeat(runtime, since=requested_at) and time.monotonic() < deadline:
                time.sleep(.1)
            if not heartbeat(runtime, since=requested_at):
                raise RuntimeError('BEV 服务未运行，请从原桌面入口重新打开系统或在宿主机执行 manage.sh up')
            if args.action == 'start':
                control['enabled'] = True
                atomic_json(runtime / 'control.json', control)
        status = heartbeat(runtime)
        print(json.dumps(status or {'state': 'unavailable', 'reason': '无有效 BEV 服务心跳'}, ensure_ascii=False))
        return 0 if status else 1


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
        print(str(exc), file=sys.stderr)
        raise SystemExit(1)
