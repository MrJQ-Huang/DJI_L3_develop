"""Own only the host relay and ROS children launched by scripts/perception/lidar.sh."""
import argparse
import fcntl
import hashlib
import io
import json
import os
from pathlib import Path
import queue
import signal
import struct
import subprocess
import sys
import threading
import time
import uuid

import numpy as np

from ..calibration import load_session
from .history import CloudHistoryError, CloudHistoryWriter

ROOT = Path(__file__).resolve().parents[3]
DRIVER = "/workspace/calibration_system/integrated_calibration/drivers/hesai_at128/build/at128_bridge"


def atomic_bytes(path, payload):
    temporary = path.with_name("." + path.name + "." + uuid.uuid4().hex + ".tmp")
    try:
        temporary.write_bytes(payload)
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def atomic_json(path, data):
    atomic_bytes(path, (json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n").encode())


def read_json(path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return {}


def birth(pid):
    try:
        fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
        return fields[19] if fields[0] != "Z" else None
    except (OSError, IndexError):
        return None


def owned(record):
    if not record or not record.get("birth") or birth(record.get("pid")) != record["birth"]:
        return False
    try:
        cmd = Path(f"/proc/{record['pid']}/cmdline").read_bytes().split(b"\0")
        return b"calibration_system.perception.fusion.lifecycle" in cmd and record["token"].encode() in cmd
    except (OSError, KeyError):
        return False


def docker_python(container, code):
    # Shell program is constant; all dynamic code is an argv element, never evaluated as shell.
    return ["docker", "exec", "-i", "-e", "PYTHONDONTWRITEBYTECODE=1", container, "bash", "-c",
            'source /opt/ros/humble/setup.bash && exec python3 -u -c "$1"', "perception-lidar", code]


def container_path(container, host_path):
    mounts = json.loads(subprocess.check_output(["docker", "inspect", container, "--format", "{{json .Mounts}}"], text=True))
    host_path = Path(host_path).resolve()
    candidates = sorted(mounts, key=lambda m: len(m.get("Source", "")), reverse=True)
    for mount in candidates:
        source = Path(mount["Source"])
        if host_path.is_relative_to(source):
            return str(Path(mount["Destination"]) / host_path.relative_to(source))
    raise ValueError("session is not visible through the existing container mounts; no mounts will be changed")


def make_spec(args, token):
    calibration = load_session(args.session)
    manifest = json.loads(Path(calibration.provenance["session_path"]).read_text())
    profile = dict(calibration.lidars[args.lidar])
    registered = manifest["laser"][args.lidar]["profile"]
    for key in ("correction_sha256", "firetimes_sha256"):
        if key in registered:
            profile[key] = registered[key]
    sources = {"calibration_system/__init__.py": "", "calibration_system/perception/__init__.py": ""}
    for directory in (ROOT / "calibration_system/perception/calibration", ROOT / "calibration_system/perception/fusion"):
        for path in directory.glob("*.py"):
            if path.name not in ("remote.py", "lifecycle.py"):
                sources[str(path.relative_to(ROOT))] = path.read_text()
    try:
        code_root = container_path(args.container, ROOT)
    except ValueError:
        code_root = None
    hashes = {name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest() for name in sources}
    return dict(token=token, sources={} if code_root else sources, code_root=code_root,
                source_hashes=hashes if code_root else {}, lidar=args.lidar, profile=profile,
                session=container_path(args.container, calibration.provenance["session_path"]),
                start_driver=args.start_driver, driver_binary=args.driver_binary,
                up_vector=args.up_vector, uncertainty=args.timestamp_uncertainty,
                calibration_errors=calibration.lidar_errors.get(args.lidar, []))


PROBE = r'''
import hashlib,json,os,subprocess,sys,time
from pathlib import Path
sys.path.insert(0,"/workspace")
from calibration_system.integrated_calibration.lidar.devices import read_identity
import rclpy,numpy,cv2
s=json.loads(sys.stdin.readline())
p=s["profile"]
if s.get("code_root"):
    for name,expected in s["source_hashes"].items():
        if hashlib.sha256((Path(s["code_root"])/name).read_bytes()).hexdigest()!=expected:
            raise ValueError("mounted source differs from host: "+name)
bindings=[]
for table in ("/proc/net/udp","/proc/net/udp6"):
    for line in Path(table).read_text().splitlines()[1:]:
        row=line.split()
        if int(row[1].rsplit(":",1)[1],16)==int(p["port"]):
            bindings.append({"table":table,"local":row[1],"inode":row[9]})
if s["start_driver"] and bindings:
    raise RuntimeError("UDP port already occupied (including other containers): "+str(bindings))
identity=read_identity(s["lidar"],p)
files={}
for name in ("correction","firetimes"):
    if p.get(name):
        path=Path(p[name]); digest=hashlib.sha256(path.read_bytes()).hexdigest()
        expected=p.get(name+"_sha256")
        if not expected or digest!=expected: raise ValueError(name+" digest is missing/mismatched")
        files[name]={"path":str(path),"sha256":digest,"matches":True}
topics=subprocess.run(["ros2","topic","list","--no-daemon","--spin-time","1"],capture_output=True,text=True,timeout=8,check=True).stdout.splitlines()
print(json.dumps({"identity":identity,"topic":p["topic"],"frame":p["frame"],"existing_topics":topics,
 "topic_present":p["topic"] in topics,"udp_bindings":bindings,"source_mode":"mounted" if s.get("code_root") else "temporary_bundle","code_root":s.get("code_root"),"files":files,"driver_exists":os.access(s["driver_binary"],os.X_OK),
 "ros_domain_id":os.environ.get("ROS_DOMAIN_ID","0"),"ros_python":sys.executable,"numpy":numpy.__version__,"opencv":cv2.__version__,"time_namespace_offsets":Path("/proc/self/timens_offsets").read_text(),
 "remote_monotonic":time.monotonic(),"header_timestamp_semantics":"original driver node->now(): host publish time, not hardware exposure",
 "calibration_errors":s["calibration_errors"]}))
'''


def probe(args, spec):
    result = subprocess.run(docker_python(args.container, PROBE), input=json.dumps(spec) + "\n",
                            text=True, capture_output=True, timeout=20)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or "container probe failed")
    data = json.loads(result.stdout)
    data["host_time_namespace_offsets"] = Path("/proc/self/timens_offsets").read_text()
    if data["time_namespace_offsets"] != data["host_time_namespace_offsets"]:
        raise RuntimeError("host/container monotonic time namespaces differ")
    if not data["driver_exists"] and args.start_driver:
        raise RuntimeError("existing driver missing; no build or installation performed")
    if args.start_driver and data["topic_present"]:
        raise RuntimeError("requested topic already has a stream; use attach mode without --start-driver")
    return data


def framed_payloads(stream):
    def exact(count):
        pieces, remaining = [], count
        while remaining:
            piece = stream.read(remaining)
            if not piece:
                raise EOFError("ROS bridge stream ended")
            pieces.append(piece)
            remaining -= len(piece)
        return b"".join(pieces)
    while True:
        header = exact(16)
        if header[:8] != b"AGPCNPZ1":
            raise ValueError("unexpected bytes on complete-cloud transport")
        size = struct.unpack("!Q", header[8:])[0]
        if not 0 < size <= 512 * 1024 * 1024:
            raise ValueError("cloud transport size invalid")
        yield exact(size)


def relay_metadata(payload, profile):
    with np.load(io.BytesIO(payload), allow_pickle=False) as archive:
        metadata = json.loads(str(archive["metadata"].item()))
        points = archive["xyz"]
        if (metadata.get("version") != 1 or metadata.get("serial") != profile["serial"]
                or metadata.get("frame_id") != profile["frame"] or metadata.get("clock_domain") != "host_monotonic"
                or metadata.get("full_resolution") is not True or metadata.get("unit") != "m"
                or points.ndim != 2 or points.shape[1] != 3):
            raise ValueError("relayed cloud identity/layout mismatch")
        age = time.monotonic() - metadata["timestamp"]
        if not np.isfinite(age) or age < -.01 or age > 2:
            raise ValueError("relayed cloud stale or monotonic clock mismatch")
        metadata.update(point_count=len(points), finite_point_count=int(np.isfinite(points).all(axis=1).sum()),
                        relay_age_s=age)
        return metadata


def run(args, owner_file, status_file, cloud_file, log_file):
    stop = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: stop.set())
    token = args.token or uuid.uuid4().hex
    spec = make_spec(args, token)
    status = dict(state="probing", pid=os.getpid(), birth=birth(os.getpid()), token=token,
                  lidar_id=args.lidar, container=args.container, cloud_path=str(cloud_file),
                  start_driver=args.start_driver, frames=0)
    atomic_json(status_file, status)
    remote = None
    history = None
    errors = []
    pending = queue.Queue(maxsize=8)
    started = time.monotonic()
    exit_code = 0
    try:
        status["probe"] = probe(args, spec)
        history = CloudHistoryWriter(cloud_file.parent, args.lidar, generation=token)
        status.update(history_manifest=str(history.path), history_capacity=history.capacity,
                      history_max_age_s=history.max_age_s)
        status["state"] = "waiting_for_cloud"
        atomic_json(status_file, status)
        code = (Path(__file__).with_name("remote.py")).read_text()
        with log_file.open("ab", buffering=0) as log:
            remote = subprocess.Popen(docker_python(args.container, code), stdin=subprocess.PIPE,
                                      stdout=subprocess.PIPE, stderr=log)
            remote.stdin.write((json.dumps(spec) + "\n").encode())
            remote.stdin.flush()

            def read_frames():
                try:
                    for payload in framed_payloads(remote.stdout):
                        # Bounded queue: drop only whole scans, never points.
                        if pending.full():
                            try:
                                pending.get_nowait()
                            except queue.Empty:
                                pass
                        pending.put_nowait(payload)
                except Exception as exc:
                    errors.append(str(exc))

            thread = threading.Thread(target=read_frames, daemon=True)
            thread.start()
            last_heartbeat = 0
            while not stop.is_set():
                now = time.monotonic()
                if args.duration and now - started >= args.duration:
                    break
                if remote.poll() is not None:
                    raise RuntimeError("container supervisor exited; inspect " + str(log_file))
                if now - last_heartbeat >= 1:
                    remote.stdin.write(b"heartbeat\n")
                    remote.stdin.flush()
                    last_heartbeat = now
                try:
                    payload = pending.get(timeout=.1)
                except queue.Empty:
                    if errors:
                        raise RuntimeError(errors[0])
                    if not status["frames"] and now - started > args.start_timeout:
                        raise RuntimeError("no full cloud within startup deadline")
                    continue
                metadata = relay_metadata(payload, spec["profile"])
                try:
                    history.publish_payload(payload)
                except CloudHistoryError as exc:
                    if str(exc) != "history_cloud_stale_or_future" or metadata["timestamp"] > time.monotonic():
                        raise
                    status["expired_frames"] = status.get("expired_frames", 0) + 1
                    continue
                atomic_bytes(cloud_file, payload)
                if not status["frames"]:
                    status["first_timestamp"] = metadata["timestamp"]
                    status["min_points"] = metadata["point_count"]
                    status["max_points"] = metadata["point_count"]
                    status["max_relay_age_s"] = metadata["relay_age_s"]
                status["min_points"] = min(status["min_points"], metadata["point_count"])
                status["max_points"] = max(status["max_points"], metadata["point_count"])
                status["max_relay_age_s"] = max(status["max_relay_age_s"], metadata["relay_age_s"])
                span = metadata["timestamp"] - status["first_timestamp"]
                status["observed_frame_rate_hz"] = status["frames"] / span if span > 0 else None
                status.update(state="streaming", frames=status["frames"] + 1, latest=metadata,
                              updated_monotonic=time.monotonic())
                atomic_json(status_file, status)
    except Exception as exc:
        exit_code = 1
        status["error"] = f"{type(exc).__name__}: {exc}"
        print(status["error"], file=sys.stderr, flush=True)
    finally:
        # Invalidate history before waiting for our ROS children to exit.
        if history is not None:
            try:
                history.close()
            except OSError as exc:
                status["history_cleanup_error"] = str(exc)
                exit_code = 1
        if remote is not None:
            try:
                remote.stdin.write(b"stop\n")
                remote.stdin.flush()
                remote.stdin.close()
            except (BrokenPipeError, OSError):
                pass
            try:
                remote.wait(timeout=18)
            except subprocess.TimeoutExpired:
                # Container has a 10s heartbeat watchdog and closes only its own
                # child process groups. Never kill unrelated ROS/driver processes.
                status["cleanup_error"] = "container supervisor did not exit within cleanup deadline"
                exit_code = 1
            status["remote_exit_code"] = remote.poll()
            if remote.poll() not in (0, None):
                exit_code = 1
                status.setdefault("error", "container supervisor returned nonzero")
            remote.stdout.close()
        status.update(state="stopped" if exit_code == 0 else "failed", stopped_monotonic=time.monotonic(),
                      elapsed_s=time.monotonic() - started)
        if not status["frames"]:
            exit_code = 1
            status.update(state="failed", error=status.get("error", "no full cloud received"))
        atomic_json(status_file, status)
        if read_json(owner_file).get("token") == token:
            owner_file.unlink(missing_ok=True)
    print(json.dumps(status, ensure_ascii=False), flush=True)
    return exit_code


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("probe", "sample", "start", "stop", "status", "_run"))
    parser.add_argument("--lidar", choices=("AT128", "QT128"), required=True)
    parser.add_argument("--session", default=os.environ.get("PERCEPTION_SESSION"))
    parser.add_argument("--container", default=os.environ.get("PERCEPTION_LIDAR_CONTAINER", "agps-perception-ui"))
    parser.add_argument("--runtime-dir", default=os.environ.get("PERCEPTION_RUNTIME", str(ROOT / "data/perception/runtime")))
    parser.add_argument("--start-driver", action="store_true", help="Start the existing original binary; default attaches to an existing topic")
    parser.add_argument("--driver-binary", default=DRIVER)
    parser.add_argument("--up-vector", nargs=3, type=float, default=(0, 0, 1))
    parser.add_argument("--timestamp-uncertainty", type=float, default=0.)
    parser.add_argument("--duration", type=float, default=0., help="Sample defaults to 12s; start defaults to until stopped")
    parser.add_argument("--start-timeout", type=float, default=20.)
    parser.add_argument("--token", help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if args.action in ("start", "sample", "probe", "_run") and not args.session:
        parser.error("--session or PERCEPTION_SESSION is required; session selection is never guessed")
    if (not np.isfinite([args.duration, args.start_timeout, args.timestamp_uncertainty]).all()
            or args.duration < 0 or args.start_timeout <= 0 or args.timestamp_uncertainty < 0
            or not np.isfinite(args.up_vector).all() or not np.isclose(np.linalg.norm(args.up_vector), 1, atol=1e-4)):
        parser.error("invalid duration/timeout/uncertainty/up-vector")
    if args.action == "probe":
        print(json.dumps(probe(args, make_spec(args, uuid.uuid4().hex)), ensure_ascii=False, indent=2))
        return 0
    runtime = Path(args.runtime_dir).expanduser().resolve() / "clouds"
    runtime.mkdir(parents=True, exist_ok=True)
    owner = runtime / f".{args.lidar}.owner.json"
    status = runtime / f"{args.lidar}.status.json"
    cloud = runtime / f"{args.lidar}.npz"
    log = runtime / f"{args.lidar}.log"
    if args.action == "_run":
        return run(args, owner, status, cloud, log)
    with (runtime / f".{args.lidar}.control.lock").open("a+b") as control:
        fcntl.flock(control, fcntl.LOCK_EX)
        record = read_json(owner)
        running = owned(record)
        if args.action == "status":
            print(json.dumps({"running": running, "owner": record if running else None, "stream": read_json(status)}, ensure_ascii=False, indent=2))
            return 0
        if args.action == "stop":
            if running:
                os.kill(record["pid"], signal.SIGTERM)
                deadline = time.monotonic() + 25
                while owned(record) and time.monotonic() < deadline:
                    time.sleep(.1)
                if owned(record):
                    raise RuntimeError("owned supervisor has not exited; no unrelated processes were signalled")
            owner.unlink(missing_ok=True)
            print(json.dumps({"running": False, "stopped_owned_pid": record.get("pid") if running else None,
                              "status": read_json(status)}))
            return 0
        if running:
            raise RuntimeError("this runtime already has an owned LiDAR relay")
        token = uuid.uuid4().hex
        duration = args.duration or (12. if args.action == "sample" else 0.)
        command = [sys.executable, "-m", "calibration_system.perception.fusion.lifecycle", "_run",
                   "--lidar", args.lidar, "--session", str(Path(args.session).resolve()), "--container", args.container,
                   "--runtime-dir", str(runtime.parent), "--driver-binary", args.driver_binary,
                   "--duration", str(duration), "--start-timeout", str(args.start_timeout), "--token", token,
                   "--timestamp-uncertainty", str(args.timestamp_uncertainty), "--up-vector", *map(str, args.up_vector)]
        if args.start_driver:
            command.append("--start-driver")
        # Parent controls lifetime via a verified PID birth-time plus run token.
        with log.open("ab", buffering=0) as logfile:
            child = subprocess.Popen(command, cwd=ROOT, stdin=subprocess.DEVNULL, stdout=logfile,
                                     stderr=subprocess.STDOUT, start_new_session=True)
        atomic_json(owner, dict(pid=child.pid, birth=birth(child.pid), token=token))
        # stop/status must remain available while sample/start waits.
        fcntl.flock(control, fcntl.LOCK_UN)
        if args.action == "start":
            deadline = time.monotonic() + args.start_timeout + 2
            while time.monotonic() < deadline:
                state = read_json(status)
                if state.get("token") == token and state.get("state") == "streaming":
                    print(json.dumps(state, ensure_ascii=False))
                    return 0
                if child.poll() is not None:
                    raise RuntimeError("LiDAR relay failed; inspect " + str(log))
                time.sleep(.1)
            os.kill(child.pid, signal.SIGTERM)
            child.wait(timeout=25)
            raise RuntimeError("LiDAR startup deadline exceeded; owned processes stopped")
        try:
            result = child.wait(timeout=duration + 45)
        except (KeyboardInterrupt, subprocess.TimeoutExpired):
            if child.poll() is None:
                os.kill(child.pid, signal.SIGTERM)
                child.wait(timeout=25)
            result = 1
        finally:
            if read_json(owner).get("token") == token:
                owner.unlink(missing_ok=True)
        print(json.dumps(read_json(status), ensure_ascii=False, indent=2))
        return result


if __name__ == "__main__":
    raise SystemExit(main())
