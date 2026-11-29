#!/usr/bin/env python3
"""Host worker lifecycle with flock, PID birth-time verification and SIGTERM."""
import argparse
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[2]


def read_json(path):
    try:
        value = json.loads(path.read_text())
        return value if isinstance(value, dict) else None
    except (OSError, ValueError):
        return None


def process_birth(pid):
    try:
        fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
        return fields[19] if fields[0] != "Z" else None
    except (OSError, IndexError):
        return None


def owned(record):
    if not isinstance(record, dict) or type(record.get("pid")) is not int:
        return False
    if record["pid"] <= 1 or not record.get("birth") or process_birth(record["pid"]) != record["birth"]:
        return False
    try:
        proc = Path(f"/proc/{record['pid']}")
        command = [x.decode() for x in (proc / "cmdline").read_bytes().split(b"\0") if x]
        return (command == record.get("command") and "calibration_system.perception.cli" in command
                and "worker" in command and proc.stat().st_uid == os.geteuid()
                and (proc / "cwd").resolve() == Path(record.get("cwd", str(ROOT)))
                and record.get("boot_id", boot_id()) == boot_id())
    except (OSError, UnicodeError, TypeError, ValueError):
        return False


def boot_id():
    return Path("/proc/sys/kernel/random/boot_id").read_text().strip()


def atomic_json(path, value):
    temporary = path.with_name(path.name + "." + uuid.uuid4().hex + ".tmp")
    try:
        with temporary.open("x") as stream:
            json.dump(value, stream, sort_keys=True, indent=2, allow_nan=False)
            stream.flush()
            os.fsync(stream.fileno())
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()


def file_digest(path):
    with Path(path).open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def runtime_locked(runtime):
    with (runtime / "worker.lock").open("a+b") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            return False
        except BlockingIOError:
            return True


def stop_owned(record):
    # pidfd pins the verified process even if a PID is recycled concurrently.
    try:
        fd = os.pidfd_open(record["pid"])
    except ProcessLookupError:
        return True
    try:
        if not owned(record):
            return False
        signal.pidfd_send_signal(fd, signal.SIGTERM)
    finally:
        os.close(fd)
    deadline = time.monotonic() + 20
    while owned(record) and time.monotonic() < deadline:
        time.sleep(0.1)
    return not owned(record)


def desired_configuration(args, runtime, record, env):
    source = Path(args.config).expanduser().resolve(strict=True)
    default = ROOT / "calibration_system/perception/configs/default.json"
    effective = json.loads(default.read_text())
    override = json.loads(source.read_text())
    if not isinstance(effective, dict) or not isinstance(override, dict):
        raise ValueError("Config must be a JSON object")
    effective.update(override)
    model = Path(args.model or effective.get("model") or os.environ.get("PERCEPTION_MODEL") or "").expanduser().resolve(strict=True)
    if not model.is_file() or model.suffix.lower() != ".pt" or model.stat().st_size == 0:
        raise ValueError("A nonempty local .pt model is required")
    device = args.device
    selected = {"device": device, "fallback_reason": None}
    if device == "auto":
        if record:
            # A duplicate start must not trigger GPU work or silently change device.
            selected = {key: record.get(key) for key in ("device", "gpu", "fallback_reason")}
        else:
            try:
                result = subprocess.run([sys.executable, str(Path(__file__).resolve()), "probe"],
                                        env=env, cwd=ROOT, text=True, capture_output=True, timeout=45, check=True)
                selected = json.loads(result.stdout.strip().splitlines()[-1])
            except (subprocess.SubprocessError, ValueError, IndexError) as exc:
                selected = {"device": "cpu", "fallback_reason": f"GPU probe failed: {exc}"}
    effective.update(model=str(model), runtime_dir=str(runtime), device=selected["device"])
    if args.max_age_s is not None:
        effective["max_age_s"] = args.max_age_s
    if not math.isfinite(float(effective["max_age_s"])) or float(effective["max_age_s"]) <= 0:
        raise ValueError("max_age_s must be finite and positive")
    if args.fusion is not None:
        effective["fusion_enabled"] = args.fusion
    for key in ("calibration_session", "lidar_runtime_dir"):
        value = getattr(args, key) or effective.get(key)
        effective[key] = str(Path(value).expanduser().resolve()) if value else None
    if effective.get("fusion_enabled") and not effective.get("lidar_runtime_dir"):
        effective["lidar_runtime_dir"] = str(runtime / "clouds")
    identity = {"schema": 2, "cwd": str(ROOT), "python": os.path.abspath(sys.executable),
                "config_source": str(source), "config_source_sha256": digest(override),
                "effective_config": effective, "model_sha256": file_digest(model),
                "environment": {key: env.get(key) for key in
                                ("CUDA_VISIBLE_DEVICES", "OMP_NUM_THREADS", "YOLO_OFFLINE", "YOLO_AUTOINSTALL")}}
    return identity, selected


def differences(old, new, prefix=""):
    if isinstance(old, dict) and isinstance(new, dict):
        return [change for key in sorted(set(old) | set(new))
                for change in differences(old.get(key), new.get(key), f"{prefix}.{key}".strip("."))]
    return [] if old == new else [{"field": prefix, "running": old, "requested": new}]


def clean_environment():
    env = os.environ.copy()
    for key in list(env):
        if key in {"PYTHONPATH", "PYTHONHOME", "LD_LIBRARY_PATH", "LD_PRELOAD", "CMAKE_PREFIX_PATH"} or key.startswith(("ROS_", "AMENT_", "COLCON_")):
            env.pop(key)
    env["PYTHONNOUSERSITE"] = "1"
    env["PATH"] = str(Path(sys.executable).parent) + ":/usr/local/bin:/usr/bin:/bin"
    return env


def probe():
    try:
        import torch
        import torchvision
        if not torch.cuda.is_available():
            raise RuntimeError("torch.cuda.is_available() is False")
        with torch.inference_mode():
            x = torch.randn(1, 3, 32, 32, device="cuda")
            y = torch.nn.Conv2d(3, 8, 3).cuda()(x)
            m = torch.randn(32, 32, device="cuda")
            assert torch.isfinite(y).all().item() and torch.isfinite(m @ m).all().item()
            torchvision.ops.nms(torch.tensor([[0., 0., 10., 10.]], device="cuda"),
                                torch.tensor([0.9], device="cuda"), 0.5)
            torch.cuda.synchronize()
        return {"device": "0", "gpu": torch.cuda.get_device_name(0), "fallback_reason": None}
    except Exception as exc:
        return {"device": "cpu", "fallback_reason": f"{type(exc).__name__}: {exc}"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["start", "stop", "status", "probe"], nargs="?", default="start")
    parser.add_argument("--runtime-dir", default=os.environ.get("PERCEPTION_RUNTIME", str(ROOT / "data/perception/runtime")))
    parser.add_argument("--config", default=os.environ.get("PERCEPTION_CONFIG", str(ROOT / "calibration_system/perception/configs/default.json")))
    parser.add_argument("--model")
    parser.add_argument("--device", default=os.environ.get("PERCEPTION_DEVICE", "auto"))
    parser.add_argument("--max-age-s", type=float)
    parser.add_argument("--fusion", action=argparse.BooleanOptionalAction, default=None)
    parser.add_argument("--calibration-session")
    parser.add_argument("--lidar-runtime-dir")
    args = parser.parse_args()
    if args.max_age_s is not None and (not math.isfinite(args.max_age_s) or args.max_age_s <= 0):
        parser.error("--max-age-s must be finite and positive")
    if args.action == "probe":
        print(json.dumps(probe()))
        return 0
    runtime = Path(args.runtime_dir).expanduser().resolve()
    runtime.mkdir(parents=True, exist_ok=True)
    pid_file = runtime / ".host-worker.json"
    log_file = runtime / "host-worker.log"
    with (runtime / ".host-control.lock").open("a+b") as control:
        fcntl.flock(control, fcntl.LOCK_EX)
        record = read_json(pid_file)
        running = owned(record)
        locked = runtime_locked(runtime)
        if args.action == "status":
            health = read_json(runtime / "health.json")
            if not running or not health or health.get("pid") != record["pid"]:
                health = None
            age = time.monotonic() - health["updated_monotonic"] if health and isinstance(health.get("updated_monotonic"), (int, float)) else None
            print(json.dumps({"running": running or locked, "managed": running,
                              "unmanaged_worker": locked and not running,
                              "process": record if running else None, "runtime_dir": str(runtime),
                              "log": str(log_file), "health": health, "heartbeat_age_s": age,
                              "configuration_recorded": bool(running and record.get("identity"))}, ensure_ascii=False))
            return 0 if running else (4 if locked else 3)
        if args.action == "stop":
            if not running and locked:
                print(json.dumps({"error": "unmanaged_worker", "message": "Refusing to signal an unknown worker; runtime lock is held."}))
                return 4
            if running and not stop_owned(record):
                print(json.dumps({"error": "stop_incomplete", "message": "Identity changed or SIGTERM did not stop worker within 20s; no forced kill sent."}))
                return 1
            if runtime_locked(runtime):
                print(json.dumps({"error": "runtime_still_locked", "message": "Another worker owns this runtime; no signal sent to it."}))
                return 4
            pid_file.unlink(missing_ok=True)
            print(json.dumps({"running": False, "stopped_pid": record["pid"] if running else None}))
            return 0
        if not running and locked:
            print(json.dumps({"error": "unmanaged_worker", "message": "Runtime already belongs to an unknown worker; refusing duplicate start."}))
            return 4
        env = clean_environment()
        try:
            identity, selected = desired_configuration(args, runtime, record if running else None, env)
        except (OSError, ValueError, TypeError, KeyError) as exc:
            print(json.dumps({"error": "invalid_configuration", "message": str(exc)}))
            return 2
        if running:
            previous = record.get("identity")
            changed = differences(previous, identity) if previous else []
            if not previous or changed:
                print(json.dumps({"error": "configuration_mismatch" if previous else "configuration_unverified",
                                  "pid": record["pid"], "needs_restart": True, "changes": changed,
                                  "message": "Worker retained unchanged. Stop this managed worker, then start with the requested configuration. Legacy records cannot prove loaded config contents."}, ensure_ascii=False))
                return 4
            print(json.dumps({"already_running": True, **record}))
            return 0
        effective = identity["effective_config"]
        snapshot = runtime / (".host-worker-config-" + uuid.uuid4().hex + ".json")
        atomic_json(snapshot, effective)
        command = [sys.executable, "-m", "calibration_system.perception.cli", "worker",
                   "--runtime-dir", str(runtime), "--config", str(snapshot),
                   "--model", effective["model"], "--device", str(effective["device"]),
                   "--max-age-s", str(effective["max_age_s"])]
        if effective.get("fusion_enabled"):
            command.append("--fusion")
        for key in ("calibration_session", "lidar_runtime_dir"):
            if effective.get(key):
                command.extend(["--" + key.replace("_", "-"), effective[key]])
        with log_file.open("ab", buffering=0) as log:
            child = subprocess.Popen(command, cwd=ROOT, env=env, stdin=subprocess.DEVNULL,
                                     stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        record = {"pid": child.pid, "birth": process_birth(child.pid), "boot_id": boot_id(),
                  "cwd": str(ROOT), "python": sys.executable, "model": effective["model"],
                  "config": identity["config_source"], "config_snapshot": str(snapshot),
                  "identity": identity, "identity_sha256": digest(identity), "command": command, **selected}
        try:
            atomic_json(pid_file, record)
        except BaseException:
            stop_owned(record)
            raise
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            if child.poll() is not None:
                pid_file.unlink(missing_ok=True)
                print(json.dumps({"error": "worker_exited", "exit_code": child.returncode, "log": str(log_file)}))
                return 1
            health = read_json(runtime / "health.json")
            if health and health.get("pid") == child.pid and health.get("state") in {"running", "inferencing"}:
                print(json.dumps({"running": True, "runtime_dir": str(runtime), "log": str(log_file), **record}))
                return 0
            time.sleep(0.1)
        print(json.dumps({"error": "heartbeat_timeout", "pid": child.pid, "log": str(log_file),
                          "message": "Worker retained for inspection; use status/stop."}))
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
