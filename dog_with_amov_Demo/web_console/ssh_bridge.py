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
import tarfile
import time
import numpy as np
from dog_perception.dataset_recorder import SAFE_SESSION_RE, unpack_tbin_lz4
from dog_perception.wire_stream import iter_packets, CH_JOINT, unpack_joint_frame

ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = ROOT.parent
KEY = Path.home() / ".ssh/id_ed25519_x30"
REMOTE = "/home/ysc/dog_with_amov_bridge"
UAV_REMOTE = "/home/amov/MrJQ_develop/p450_perception"
DOG_DATASETS_DIR = "/home/ysc/dog_with_amov_data/datasets"
UAV_DATASETS_DIR = "/home/amov/MrJQ_develop/datasets"
FILES = (
    "remote/x30_joint_perception.py",
    "remote/x30_onboard_perception.py",
    "remote/x30_cloud_sender.py",
    "dog_perception/wire_stream.py",
    "dog_perception/onboard_detector.py",
    "dog_perception/dataset_recorder.py",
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
    "dataset_recorder.py",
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


def ssh(host, user, password=False, bulk=False):
    if not re.fullmatch("[a-zA-Z_][a-zA-Z0-9_-]*", user):
        raise ValueError("用户名无效")
    args = [
        "ssh",
        "-T",
        "-o",
        "ConnectTimeout=6",
        "-o",
        "ServerAliveInterval=" + ("15" if bulk else "5"),
        "-o",
        "ServerAliveCountMax=" + ("6" if bulk else "3"),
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


def _remote_scan_code(base_dir: str, sub_name: str, cloud_dir: str) -> str:
    return (
        "import json,os\n"
        "from pathlib import Path\n"
        "root=Path(%r)\n"
        "out={}\n"
        "if root.is_dir():\n"
        " for d in sorted(root.iterdir()):\n"
        "  sub=d/%r\n"
        "  if not sub.is_dir(): continue\n"
        "  mf=sub/'manifest.json'\n"
        "  frames=0; total=0\n"
        "  if mf.is_file():\n"
        "   try:\n"
        "    m=json.loads(mf.read_text(encoding='utf-8'))\n"
        "    frames=int(m.get('frames_written',0)); total=int(m.get('bytes_written',0))\n"
        "   except Exception: pass\n"
        "  if total<=0:\n"
        "   for r,_,fs in os.walk(str(sub)):\n"
        "    for f in fs: total+=os.path.getsize(os.path.join(r,f))\n"
        "  if frames<=0 and (sub/%r).is_dir():\n"
        "   frames=sum(1 for f in (sub/%r).iterdir() if f.name.endswith('.tbin.lz4'))\n"
        "  out[d.name]={'frames':frames,'bytes':total}\n"
        "print(json.dumps(out))\n"
    ) % (base_dir, sub_name, cloud_dir, cloud_dir)


def list_remote_datasets(host, user, uav_host="amov-uav"):
    if not re.fullmatch("[a-zA-Z0-9_.-]+", uav_host):
        raise ValueError("无人机主机别名无效")
    dog_code = _remote_scan_code(DOG_DATASETS_DIR, "dog_x30", "clouds")
    dog_cached_uav_code = _remote_scan_code(DOG_DATASETS_DIR, "uav_p450", "raw_clouds")
    dog_raw = run(ssh(host, user) + ["python3 -c " + shlex.quote(dog_code)])
    dog_map = json.loads(dog_raw.decode("utf-8", errors="replace").strip() or "{}")

    uav_map = {}
    try:
        cached_raw = run(ssh(host, user) + ["python3 -c " + shlex.quote(dog_cached_uav_code)])
        uav_map.update(json.loads(cached_raw.decode("utf-8", errors="replace").strip() or "{}"))
    except Exception:
        pass

    uav_code = _remote_scan_code(UAV_DATASETS_DIR, "uav_p450", "raw_clouds")
    uav_cmd = (
        "ssh -o BatchMode=yes -o ConnectTimeout=3 "
        + shlex.quote(uav_host)
        + " "
        + shlex.quote("python3 -c " + shlex.quote(uav_code))
    )
    try:
        uav_raw = run(ssh(host, user) + [uav_cmd])
        uav_map.update(json.loads(uav_raw.decode("utf-8", errors="replace").strip() or "{}"))
    except Exception:
        pass

    all_ids = sorted(set(dog_map.keys()) | set(uav_map.keys()), reverse=True)
    sessions = []
    for sid in all_ids:
        if not SAFE_SESSION_RE.fullmatch(sid):
            continue
        d_info = dog_map.get(sid)
        u_info = uav_map.get(sid)
        d_bytes = int(d_info["bytes"]) if d_info else 0
        u_bytes = int(u_info["bytes"]) if u_info else 0
        sessions.append(
            {
                "session_id": sid,
                "has_dog": bool(d_info),
                "has_uav": bool(u_info),
                "dog_frames": int(d_info["frames"]) if d_info else 0,
                "uav_frames": int(u_info["frames"]) if u_info else 0,
                "dog_mb": round(d_bytes / (1024 * 1024), 2),
                "uav_mb": round(u_bytes / (1024 * 1024), 2),
                "total_mb": round((d_bytes + u_bytes) / (1024 * 1024), 2),
            }
        )
    return sessions


def pick_local_folder(initial_dir=""):
    start_path = ""
    if initial_dir:
        cand = Path(initial_dir).expanduser()
        if cand.is_dir():
            start_path = str(cand.resolve())
    if os.name == "nt":
        ps_script = (
            "Add-Type -AssemblyName System.Windows.Forms; "
            "$f = New-Object System.Windows.Forms.Form; "
            "$f.TopMost = $true; $f.ShowInTaskbar = $false; "
            "$f.WindowState = 'Minimized'; "
            "$dlg = New-Object System.Windows.Forms.FolderBrowserDialog; "
            "$dlg.Description = '选择双端采集数据集拉取保存的目标文件夹'; "
            "$dlg.ShowNewFolderButton = $true; "
            "if ($env:AG_INIT_DIR -and (Test-Path $env:AG_INIT_DIR)) { $dlg.SelectedPath = $env:AG_INIT_DIR }; "
            "$res = $dlg.ShowDialog($f); "
            "$f.Dispose(); "
            "if ($res -eq [System.Windows.Forms.DialogResult]::OK) { "
            "[Console]::OutputEncoding = [System.Text.Encoding]::UTF8; "
            "Write-Output $dlg.SelectedPath }"
        )
        p = sp.run(
            ["powershell.exe", "-NoProfile", "-Sta", "-Command", ps_script],
            capture_output=True,
            timeout=180,
            env=dict(os.environ, AG_INIT_DIR=start_path),
        )
        if p.returncode == 0:
            return p.stdout.decode("utf-8", errors="replace").strip()
        return ""
    if sys.platform == "darwin":
        p = sp.run(
            ["osascript", "-e", 'POSIX path of (choose folder with prompt "选择数据集保存目录")'],
            capture_output=True,
            timeout=180,
        )
        return p.stdout.decode("utf-8", errors="replace").strip() if p.returncode == 0 else ""
    for cmd in (
        ["zenity", "--file-selection", "--directory", "--title=选择数据集保存目录"],
        ["kdialog", "--getexistingdirectory", start_path or str(Path.home())],
    ):
        try:
            p = sp.run(cmd, capture_output=True, timeout=180)
            if p.returncode == 0:
                return p.stdout.decode("utf-8", errors="replace").strip()
        except FileNotFoundError:
            continue
    return ""


def safe_extract_tar_stream(fileobj, dest_dir: Path, progress_cb=None, label="") -> int:
    """Safely stream-extract regular files/dirs from a tar pipe while blocking path traversal & symlinks."""
    dest_root = Path(dest_dir).resolve()
    dest_root.mkdir(parents=True, exist_ok=True)
    extracted_bytes = 0
    last_notify = 0
    with tarfile.open(fileobj=fileobj, mode="r|*") as tf:
        for member in tf:
            raw_name = member.name.replace("\\", "/").lstrip("/")
            if not raw_name or raw_name == ".":
                continue
            parts = Path(raw_name).parts
            if any(part in ("..", "") or ":" in part for part in parts):
                raise ValueError("拒绝不安全的归档路径: %s" % member.name)
            if member.issym() or member.islnk() or member.isdev() or member.isfifo():
                raise ValueError("拒绝非常规文件类型: %s" % member.name)
            target = (dest_root / raw_name).resolve()
            if target != dest_root and dest_root not in target.parents:
                raise ValueError("归档路径越界: %s" % member.name)
            if member.isdir():
                target.mkdir(parents=True, exist_ok=True)
            elif member.isfile():
                target.parent.mkdir(parents=True, exist_ok=True)
                src = tf.extractfile(member)
                if src is None:
                    continue
                tmp_target = target.with_name(target.name + ".part")
                file_bytes = 0
                try:
                    with tmp_target.open("wb") as out_fp:
                        while True:
                            chunk = src.read(131072)
                            if not chunk:
                                break
                            out_fp.write(chunk)
                            file_bytes += len(chunk)
                            extracted_bytes += len(chunk)
                            if progress_cb is not None and extracted_bytes - last_notify >= 1048576:
                                last_notify = extracted_bytes
                                progress_cb(label, extracted_bytes)
                    if file_bytes != member.size:
                        raise IOError(
                            "文件传输不完整 %s (%d/%d bytes)" % (raw_name, file_bytes, member.size)
                        )
                    os.replace(str(tmp_target), str(target))
                except Exception:
                    try:
                        if tmp_target.exists():
                            tmp_target.unlink()
                    except OSError:
                        pass
                    raise
    if progress_cb is not None:
        progress_cb(label, extracted_bytes)
    return extracted_bytes


def unpack_session_clouds(session_dir: Path) -> dict:
    """Unpack lossless .tbin.lz4 clouds into standard float32 .bin files for SLAM & 3D detection."""
    sdir = Path(session_dir).resolve()
    counts = {"dog_clouds": 0, "uav_raw_clouds": 0, "uav_deskewed_clouds": 0}

    # 1. Dog X30: save 4-col KITTI-compatible xyzi .bin AND 5-col xyzit .bin
    dog_clouds = sdir / "dog_x30" / "clouds"
    if dog_clouds.is_dir():
        out_xyzi = sdir / "dog_x30" / "clouds_xyzi_bin"
        out_xyzit = sdir / "dog_x30" / "clouds_xyzit_bin"
        out_xyzi.mkdir(parents=True, exist_ok=True)
        out_xyzit.mkdir(parents=True, exist_ok=True)
        for f in sorted(dog_clouds.glob("*.tbin.lz4")):
            stem = f.name[: -len(".tbin.lz4")]
            pts = unpack_tbin_lz4(f.read_bytes())
            np.ascontiguousarray(pts[:, :4], dtype="<f4").tofile(str(out_xyzi / (stem + ".bin")))
            np.ascontiguousarray(pts, dtype="<f4").tofile(str(out_xyzit / (stem + ".bin")))
            counts["dog_clouds"] += 1

    # 2. UAV P450 raw_clouds (5-col xyzit) & deskewed_clouds (4-col xyzi)
    uav_raw = sdir / "uav_p450" / "raw_clouds"
    if uav_raw.is_dir():
        out_raw = sdir / "uav_p450" / "raw_clouds_xyzit_bin"
        out_raw.mkdir(parents=True, exist_ok=True)
        for f in sorted(uav_raw.glob("*.tbin.lz4")):
            stem = f.name[: -len(".tbin.lz4")]
            pts = unpack_tbin_lz4(f.read_bytes())
            np.ascontiguousarray(pts, dtype="<f4").tofile(str(out_raw / (stem + ".bin")))
            counts["uav_raw_clouds"] += 1

    uav_desk = sdir / "uav_p450" / "deskewed_clouds"
    if uav_desk.is_dir():
        out_desk = sdir / "uav_p450" / "deskewed_clouds_xyzi_bin"
        out_desk.mkdir(parents=True, exist_ok=True)
        for f in sorted(uav_desk.glob("*.tbin.lz4")):
            stem = f.name[: -len(".tbin.lz4")]
            pts = unpack_tbin_lz4(f.read_bytes())
            np.ascontiguousarray(pts[:, :4], dtype="<f4").tofile(str(out_desk / (stem + ".bin")))
            counts["uav_deskewed_clouds"] += 1

    return counts


def resolve_target_root(target_dir: str) -> Path:
    raw = str(target_dir or "").strip()
    if not raw or raw in (".", "./datasets", ".\\datasets", "datasets"):
        return (ROOT / "datasets").resolve()
    p = Path(raw).expanduser()
    if not p.is_absolute():
        p = ROOT / p
    return p.resolve()


def _stream_remote_tar(ssh_cmd_args, dest_dir: Path, progress_cb=None, label="") -> int:
    proc = sp.Popen(ssh_cmd_args, stdin=sp.DEVNULL, stdout=sp.PIPE, stderr=sp.PIPE)
    try:
        nbytes = safe_extract_tar_stream(proc.stdout, dest_dir, progress_cb=progress_cb, label=label)
        stderr_data = proc.stderr.read()
        rc = proc.wait(timeout=15)
        if rc != 0:
            err_txt = stderr_data.decode("utf-8", errors="replace").strip()[-300:]
            raise RuntimeError(err_txt or ("%s 传输返回非零退出码 %d" % (label, rc)))
        return nbytes
    finally:
        for pipe in (proc.stdout, proc.stderr):
            if pipe is not None:
                try:
                    pipe.close()
                except Exception:
                    pass
        if proc.poll() is None:
            proc.kill()


def pull_dataset_session(
    host,
    user,
    session_id: str,
    target_dir: str = "",
    unpack_bin: bool = False,
    uav_host: str = "amov-uav",
    progress_cb=None,
) -> dict:
    if not SAFE_SESSION_RE.fullmatch(session_id or ""):
        raise ValueError("无效的采集会话编号: %r" % (session_id,))
    if not re.fullmatch("[a-zA-Z0-9_.-]+", uav_host):
        raise ValueError("无人机主机别名无效")

    out_root = resolve_target_root(target_dir)
    session_out = out_root / session_id
    session_out.mkdir(parents=True, exist_ok=True)

    pulled = {"session_id": session_id, "output_dir": str(session_out), "dog_bytes": 0, "uav_bytes": 0}
    errors = []

    # 1. Pull X30 dog_x30
    dog_parent = DOG_DATASETS_DIR + "/" + session_id
    dog_tar_cmd = "test -d %s/dog_x30 && tar -C %s -cf - dog_x30" % (
        shlex.quote(dog_parent),
        shlex.quote(dog_parent),
    )
    try:
        pulled["dog_bytes"] = _stream_remote_tar(
            ssh(host, user, bulk=True) + [dog_tar_cmd],
            session_out,
            progress_cb=progress_cb,
            label="X30 机器狗数据",
        )
    except Exception as exc:
        errors.append("X30: " + str(exc))

    # 2. Stage AMOV P450 uav_p450 onto X30 SSD via resumable rsync (up to 3 attempts), then stream to host
    uav_remote_dir = UAV_DATASETS_DIR + "/" + session_id + "/uav_p450/"
    dog_uav_cache = dog_parent + "/uav_p450"
    stage_uav_cmd = (
        "mkdir -p %s && "
        "for attempt in 1 2 3; do "
        "  rsync -a --partial --timeout=25 -e 'ssh -o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=10' "
        "  %s:%s %s/ && break; "
        "  sleep 1; "
        "done; "
        "test -f %s/manifest.json"
    ) % (
        shlex.quote(dog_uav_cache),
        shlex.quote(uav_host),
        shlex.quote(uav_remote_dir),
        shlex.quote(dog_uav_cache),
        shlex.quote(dog_uav_cache),
    )
    if progress_cb is not None:
        progress_cb("P450 无线归集至狗端缓存", 0)
    p_stage = sp.run(ssh(host, user, bulk=True) + [stage_uav_cmd], capture_output=True, timeout=600)
    if p_stage.returncode != 0:
        err_stage = p_stage.stderr.decode("utf-8", errors="replace").strip()[-240:]
        if err_stage:
            errors.append("P450 无线同步提示: " + err_stage)

    uav_tar_cmd = "test -d %s/uav_p450 && tar -C %s -cf - uav_p450" % (
        shlex.quote(dog_parent),
        shlex.quote(dog_parent),
    )
    try:
        pulled["uav_bytes"] = _stream_remote_tar(
            ssh(host, user, bulk=True) + [uav_tar_cmd],
            session_out,
            progress_cb=progress_cb,
            label="P450 无人机数据",
        )
    except Exception as exc:
        errors.append("P450: " + str(exc))

    if pulled["dog_bytes"] == 0 and pulled["uav_bytes"] == 0:
        raise RuntimeError("未找到会话数据 (%s)" % ("; ".join(errors) or session_id))

    unpacked = None
    if unpack_bin:
        if progress_cb is not None:
            progress_cb("解包标准 .bin 点云", pulled["dog_bytes"] + pulled["uav_bytes"])
        unpacked = unpack_session_clouds(session_out)

    summary = {
        "session_id": session_id,
        "pulled_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "output_dir": str(session_out),
        "dog_bytes": pulled["dog_bytes"],
        "uav_bytes": pulled["uav_bytes"],
        "unpacked_bin": unpacked,
        "warnings": errors,
    }
    (session_out / "session_summary.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    pulled["unpacked_bin"] = unpacked
    pulled["warnings"] = errors
    return pulled
