"""Native OpenSSH client. Only the fixed remote commands run in a shell."""

import hashlib
import ipaddress
import json
import os
from pathlib import Path
import re
import shlex
import socket
import subprocess as sp
import sys
import tempfile
import time
from dog_perception.wire_stream import iter_packets, CH_JOINT, unpack_joint_frame

ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = ROOT.parent
KEY = Path.home() / ".ssh/id_ed25519_x30"
REMOTE = "/home/ysc/dog_with_amov_bridge"
UAV_REMOTE = "/home/amov/MrJQ_develop/p450_perception"
FILES = (
    "remote/x30_joint_perception.py",
    "remote/x30_onboard_perception.py",
    "remote/x30_cloud_sender.py",
    "dog_perception/wire_stream.py",
    "dog_perception/onboard_detector.py",
)
CORE_FILES = (
    "air_ground_core/__init__.py",
    "air_ground_core/cdr_light.py",
    "air_ground_core/latest_slot.py",
    "air_ground_core/object_fusion.py",
    "air_ground_core/registration.py",
    "air_ground_core/uav_client.py",
    "air_ground_core/voxel_map.py",
)
UAV_FILES = (
    "lio_bridge.py",
    "server.py",
    "settings.py",
    "pointcloud_prep.py",
    "protocol.py",
    "fusion_tracker.py",
    "centerpoint.py",
    "models.py",
    "test_lio_bridge.py",
)


def probe(host):
    start = time.monotonic()
    try:
        with socket.create_connection((host, 22), timeout=2.5):
            return round((time.monotonic() - start) * 1000, 2)
    except OSError:
        return None


def ssh(host, user, password=False):
    if not re.fullmatch("[a-zA-Z_][a-zA-Z0-9_-]*", user):
        raise ValueError("用户名无效")
    args = [
        "ssh",
        "-T",
        "-o",
        "ConnectTimeout=5",
        "-o",
        "ServerAliveInterval=5",
        "-o",
        "ServerAliveCountMax=2",
        "-o",
        "StrictHostKeyChecking=accept-new",
    ]
    if password:
        args += ["-o", "PreferredAuthentications=password", "-o", "NumberOfPasswordPrompts=1"]
    else:
        args += ["-o", "BatchMode=yes"]
        if KEY.is_file():
            args += ["-i", str(KEY)]
    return args + [user + "@" + str(ipaddress.IPv4Address(host))]


def run(args, data=b"", env=None):
    p = sp.run(args, input=data, capture_output=True, timeout=25, env=env)
    if p.returncode:
        raise RuntimeError(p.stderr.decode(errors="replace")[-400:] or "SSH 操作失败")
    return p.stdout


def setup_ssh_key(host, user, password):
    args = ssh(host, user, True)
    if not isinstance(password, str) or not password or any(x in password for x in "\0\r\n"):
        raise ValueError("请输入密码")
    KEY.parent.mkdir(exist_ok=True, mode=0o700)
    if not KEY.exists():
        run(["ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-f", str(KEY)])
    pub = KEY.with_suffix(".pub").read_bytes().strip()
    if not pub.startswith(b"ssh-ed25519 ") or b"\n" in pub:
        raise ValueError("无效公钥")
    td_kwargs = {"ignore_cleanup_errors": True} if sys.version_info >= (3, 10) else {}
    with tempfile.TemporaryDirectory(**td_kwargs) as directory:
        helper = Path(directory) / "askpass"
        if os.name == "nt":
            helper = helper.with_suffix(".exe")
            src = 'public class Prompt { public static void Main(){System.Console.WriteLine(System.Environment.GetEnvironmentVariable("AG_SECRET"));}}'
            run(
                [
                    "powershell.exe",
                    "-NoProfile",
                    "-NonInteractive",
                    "-Command",
                    "Add-Type -TypeDefinition '"
                    + src
                    + "' -OutputAssembly $env:AG_HELPER -OutputType ConsoleApplication",
                ],
                env=dict(os.environ, AG_HELPER=str(helper)),
            )
        else:
            helper.write_text("""#!/bin/sh
printf '%s\\n' "$AG_SECRET"
""")
            helper.chmod(0o700)
        env = dict(
            os.environ, SSH_ASKPASS=str(helper), SSH_ASKPASS_REQUIRE="force", DISPLAY=":0", AG_SECRET=password
        )
        run(
            args
            + [
                'umask 077; mkdir -p ~/.ssh && cd ~/.ssh && touch authorized_keys && chmod 700 . && chmod 600 authorized_keys && read -r key && { grep -qxF "$key" authorized_keys || printf "\\n%s\\n" "$key" >>authorized_keys; }'
            ],
            pub + b"\n",
            env,
        )
    run(ssh(host, user) + ["true"])


def _build_atomic_stage_code(target_dir, entries):
    return """import hashlib,sys,tempfile,os
from pathlib import Path
root=Path(%r)
root.mkdir(parents=True,exist_ok=True)
with tempfile.TemporaryDirectory(dir=root) as tmp:
 for rel,n,digest in %r:
    data=sys.stdin.buffer.read(n)
    if hashlib.sha256(data).hexdigest()!=digest: raise ValueError('SHA256 mismatch: '+rel)
    compile(data,rel,'exec')
    dst=Path(tmp)/rel
    dst.parent.mkdir(parents=True,exist_ok=True)
    dst.write_bytes(data)
 for rel,_,_ in %r:
    src=Path(tmp)/rel
    out=root/rel
    out.parent.mkdir(parents=True,exist_ok=True)
    os.replace(src,out)
""" % (target_dir, entries, entries)


def sync_remote_scripts(host, user):
    items = [(Path(p).name, (ROOT / p).read_bytes().replace(b"\r\n", b"\n")) for p in FILES]
    for p in CORE_FILES:
        src = ROOT / p
        if src.is_file():
            items.append((p, src.read_bytes().replace(b"\r\n", b"\n")))
    entries = [(rel, len(blob), hashlib.sha256(blob).hexdigest()) for rel, blob in items]
    code = _build_atomic_stage_code(REMOTE, entries)
    run(ssh(host, user) + ["python3 -c " + shlex.quote(code)], b"".join(blob for _, blob in items))


def sync_uav_scripts(host, user, uav_host="amov-uav"):
    if not re.fullmatch("[a-zA-Z0-9_.-]+", uav_host):
        raise ValueError("无人机主机别名无效")
    uav_src_dir = REPO_ROOT / "uav_onboard/p450_perception"
    items = []
    for rel in UAV_FILES:
        src = uav_src_dir / rel
        if src.is_file():
            items.append((rel, src.read_bytes().replace(b"\r\n", b"\n")))
    if not items:
        raise FileNotFoundError("本地未找到 uav_onboard/p450_perception 源码目录")
    entries = [(rel, len(blob), hashlib.sha256(blob).hexdigest()) for rel, blob in items]
    code = _build_atomic_stage_code(UAV_REMOTE, entries)
    remote_cmd = "ssh -o ConnectTimeout=6 " + shlex.quote(uav_host) + " " + shlex.quote("python3 -c " + shlex.quote(code))
    run(ssh(host, user) + [remote_cmd], b"".join(blob for _, blob in items))


def launch(host, user):
    cmd = (
        "pkill -TERM -f '^python3 .*dog_with_amov_bridge/x30_(joint|onboard)_perception\\.py' 2>/dev/null || true; "
        "pkill -TERM -f '^ssh .*p450_x30_perception_ed25519' 2>/dev/null || true; "
        "sleep 0.8; "
        "source /opt/ros/noetic/setup.bash && exec python3 -u "
        + REMOTE
        + "/x30_joint_perception.py --dog-max-points 20000 --uav-max-points 12000 --no-record"
    )
    return sp.Popen(
        ssh(host, user) + ["bash -lc " + shlex.quote(cmd)], stdin=sp.PIPE, stdout=sp.PIPE, text=False
    )


def send(proc, obj):
    proc.stdin.write(json.dumps(obj, allow_nan=False).encode() + b"\n")
    proc.stdin.flush()


def frames(proc):
    buf = bytearray()
    while True:
        part = proc.stdout.read1(65536)
        if not part:
            raise EOFError("SSH 已断开，请检查终端日志")
        buf.extend(part)
        for channel, data in iter_packets(buf):
            if channel == CH_JOINT:
                yield unpack_joint_frame(data)
