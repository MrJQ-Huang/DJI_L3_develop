"""Transient container supervisor; source is sent by lidar.sh, never installed.

stdin: one JSON bootstrap line followed by heartbeat/stop lines.
stdout: full framed NPZ from the ROS child, stderr: lifecycle/driver diagnostics.
"""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time


def udp_port_bindings(port, tables=("/proc/net/udp", "/proc/net/udp6")):
    """All local addresses in the shared network namespace, including other containers."""
    matches = []
    for table in tables:
        for line in Path(table).read_text().splitlines()[1:]:
            row = line.split()
            if int(row[1].rsplit(":", 1)[1], 16) == int(port):
                matches.append({"table": str(table), "local": row[1], "inode": row[9]})
    return matches


def run_gui_bridge(spec, identity, env, stop, last_heartbeat):
    """Run the GUI subscriber here, with no grandchild to outlive QProcess.

    stdin EOF/stop and heartbeat expiry interrupt ROS spin. Qt can close without
    waiting for a supervisor plus a second process; even a forced QProcess
    destruction cannot orphan a ROS subscriber or its history writer lock.
    """
    from calibration_system.perception.fusion.bridge import main as bridge_main
    if stop.is_set():
        return
    os.environ.update(env)
    done = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, signal.default_int_handler)

    def interrupt_on_stop():
        while not done.wait(.1):
            if stop.is_set() or time.monotonic() - last_heartbeat[0] > 10:
                os.kill(os.getpid(), signal.SIGINT)
                return

    watcher = threading.Thread(target=interrupt_on_stop, daemon=True)
    try:
        watcher.start()
        bridge_main(["--session", spec["session"], "--lidar", spec["lidar"],
                     "--serial", identity["serial"], "--up-vector", *map(str, spec["up_vector"]),
                     "--timestamp-uncertainty", str(spec["uncertainty"]), "--output", spec["output"]])
    except KeyboardInterrupt:
        pass  # Stop may arrive during imports/ROS initialization as well as spin.
    finally:
        done.set()
        watcher.join(timeout=.2)


def main():
    spec = json.loads(sys.stdin.readline())
    stop = threading.Event()
    last_heartbeat = [time.monotonic()]
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())

    def controls():
        for line in sys.stdin:
            last_heartbeat[0] = time.monotonic()
            if line.strip() == "stop":
                break
        stop.set()  # Parent's pipe closing is a stop, including crashes.

    threading.Thread(target=controls, daemon=True).start()
    processes = []
    lock = None
    driver_log = None
    with tempfile.TemporaryDirectory(prefix="agps-perception-" + spec["token"] + "-") as temporary:
        temporary = Path(temporary)
        try:
            for name, text in spec["sources"].items():
                target = temporary / name
                if not target.resolve().is_relative_to(temporary):
                    raise ValueError("bootstrap path outside temporary directory")
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_text(text)
            # Identity query is read-only; never allow a topic label to stand in for SN.
            sys.path.insert(0, "/workspace")
            from calibration_system.integrated_calibration.lidar.devices import read_identity
            identity = read_identity(spec["lidar"], spec["profile"])
            print(json.dumps({"identity": identity, "token": spec["token"], "remote_pid": os.getpid()}), file=sys.stderr, flush=True)
            profile = spec["profile"]
            if spec.get("output"):
                # The GUI is a subscriber to its page's driver, never a second
                # UDP reader. Recheck calibration bytes in this child process.
                if spec["start_driver"]:
                    raise ValueError("GUI bridge must attach to the page driver")
                for name in ("correction", "firetimes"):
                    if profile.get(name):
                        digest = hashlib.sha256(Path(profile[name]).read_bytes()).hexdigest()
                        if digest != profile.get(name + "_sha256"):
                            raise ValueError(name + " digest missing/mismatched")
            code_root = spec.get("code_root") or str(temporary)
            env = os.environ.copy()
            env.update(PYTHONPATH=code_root + os.pathsep + env.get("PYTHONPATH", ""),
                       PYTHONDONTWRITEBYTECODE="1", PYTHONUNBUFFERED="1", RCUTILS_LOGGING_USE_STDOUT="0")
            # Also works for a numeric, non-root container user with HOME=/.
            env["ROS_LOG_DIR"] = str(temporary / "ros-log")
            if spec.get("output"):
                return run_gui_bridge(spec, identity, env, stop, last_heartbeat)
            if spec["start_driver"]:
                # Mirror the original launcher's per-user/UDP-port exclusion,
                # but keep the SDK's working directory/logs in our temporary dir.
                lock_root = os.environ.get("XDG_RUNTIME_DIR") or os.environ.get("TMPDIR", "/tmp")
                if not Path(lock_root).is_dir() or not os.access(lock_root, os.W_OK):
                    lock_root = "/tmp"
                lock = open(Path(lock_root) / f"air-ground-at128-{os.getuid()}-{profile['port']}.lock", "a+b")
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                bindings = udp_port_bindings(profile["port"])
                if bindings:
                    raise RuntimeError("UDP port already occupied; no second driver started: " + str(bindings))
                env.update(HESAI_MODEL=spec["lidar"], HESAI_FIRETIMES=profile.get("firetimes", ""),
                           HESAI_FRAME_ID=profile["frame"], AT128_POINTCLOUD_TOPIC=profile["topic"],
                           HESAI_NODE_NAME="perception_owned_" + spec["lidar"].lower(),
                           HESAI_PREVIEW_SOCKET=str(temporary / "unused-preview.sock"))
                driver_log = (temporary / "driver.log").open("w+b")
                driver = subprocess.Popen([spec["driver_binary"], profile["device_ip"], profile["host_ip"],
                        str(profile["port"]), profile["correction"], str(profile["source_port"])],
                        cwd=temporary, env=env, stdout=driver_log, stderr=subprocess.STDOUT,
                        stdin=subprocess.DEVNULL, start_new_session=True)
                processes.append(driver)
                print(json.dumps({"owned_driver_pid": driver.pid}), file=sys.stderr, flush=True)
            bridge = subprocess.Popen([sys.executable, "-m", "calibration_system.perception.fusion.bridge",
                    "--session", spec["session"], "--lidar", spec["lidar"], "--serial", identity["serial"],
                    "--up-vector", *map(str, spec["up_vector"]), "--timestamp-uncertainty", str(spec["uncertainty"]),
                    *(["--output", spec["output"]] if spec.get("output") else ["--stdout"])],
                    cwd=temporary, env=env, stdin=subprocess.DEVNULL, start_new_session=True)
            processes.append(bridge)
            print(json.dumps({"owned_bridge_pid": bridge.pid}), file=sys.stderr, flush=True)
            while not stop.wait(.1):
                if time.monotonic() - last_heartbeat[0] > 10:
                    raise RuntimeError("host heartbeat expired; stopping owned processes")
                if any(p.poll() is not None for p in processes):
                    raise RuntimeError("owned driver/bridge exited: " + str([p.poll() for p in processes]))
        finally:
            # Do not use pkill, ros2 lifecycle shutdown, or container stop.
            for child in reversed(processes):
                if child.poll() is None:
                    os.killpg(child.pid, signal.SIGINT)
            deadline = time.monotonic() + 5
            for child in reversed(processes):
                try:
                    child.wait(timeout=max(.1, deadline - time.monotonic()))
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait(timeout=2)
            if driver_log is not None:
                driver_log.seek(0, os.SEEK_END)
                size = driver_log.tell()
                driver_log.seek(max(0, size - 10000))
                print("OWNED_DRIVER_LOG_TAIL\n" + driver_log.read().decode(errors="replace"), file=sys.stderr, flush=True)
                driver_log.close()
            if lock is not None:
                lock.close()
            print(json.dumps({"owned_processes_closed": True, "token": spec["token"]}), file=sys.stderr, flush=True)


if __name__ == "__main__":
    main()
