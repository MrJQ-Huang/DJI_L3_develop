"""No robot, ROS or live network required."""

import ast
import asyncio
import io
import json
from pathlib import Path
import runpy
import struct
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from web_console import ssh_bridge as ssh, ws_proto as ws
from web_console.demo_sim import Demo
from web_console.server import Console
from dog_perception.wire_stream import validate_control, pack_joint_frame


def test_codec():
    d = np.array([[-100, 0, 100, 42], [0.002, -0.002, 0.004, 0]])
    data = ws.pack_frame(d, d[:1], {})
    assert ws.HEADER.unpack_from(data) == (b"AGW1", 2, 2, 1)
    assert struct.unpack_from("<9h", data, 18) == (-32768, 0, 32767, 1, -1, 2, -32768, 0, 32767)
    assert ws.pack_frame(d[:0], d[:0], {})[16:] == b"{}"


def test_x30e_and_ssh():
    d = np.ones((100, 4), np.float32)
    proc = SimpleNamespace(stdout=io.BytesIO(pack_joint_frame(d, d, {"seq": 13})), stdin=io.BytesIO())
    x, y, m = next(ssh.frames(proc))
    assert np.array_equal(x, d) and np.array_equal(y, d)
    ssh.send(proc, dict(cmd="ack", seq=m["seq"]))
    assert json.loads(proc.stdin.getvalue()) == dict(cmd="ack", seq=13)
    assert "-F" not in ssh.ssh("192.168.1.106", "ysc")
    with pytest.raises(ValueError):
        ssh.ssh("127.0.0.1", "-oProxyCommand")


def test_script_sync(monkeypatch, tmp_path):
    import subprocess, shlex

    def local(args, data):
        code = shlex.split(args[-1])[-1].replace(ssh.REMOTE, tmp_path.as_posix())
        subprocess.run([sys.executable, "-c", code], input=data, check=True)

    monkeypatch.setattr(ssh, "run", local)
    ssh.sync_remote_scripts("127.0.0.1", "ysc")
    for f in ssh.FILES:
        assert (tmp_path / Path(f).name).read_bytes() == (ROOT / f).read_bytes()
    for f in ssh.CORE_FILES:
        assert (tmp_path / f).read_bytes() == (ROOT / f).read_bytes()


def test_py38():
    extra = [ROOT / "scripts/dataset_tool.py"]
    for p in list((ROOT / "web_console").glob("*.py")) + [ROOT / f for f in ssh.FILES + ssh.CORE_FILES] + extra:
        ast.parse(p.read_text(encoding="utf8"), feature_version=8)


def test_demo():
    a = Demo()
    _, _, m = a.frame()
    assert len(m["dog_joint_states"][1]) == 12 and len(m["fused_targets"]) == 3
    a.control(dict(cmd="set_uav_config", link_enabled=False))
    d, u, m = a.frame()
    assert not len(u) and m["uav_state"] == "paused" and len(m["fused_targets"]) == 2
    a.control(dict(cmd="set_dog_config", enabled=False, record_enabled=True, model="centerpoint", grid=256))
    d, u, m = a.frame()
    assert len(d) == 20000 and not m["fused_targets"] and m["active_config"]["dog_grid"] == "320"
    assert m["sim_recorded_frames"] == 1
    a.control(dict(cmd="clear_trails"))
    assert a.distance == [0, 0]
    a.control(dict(cmd="reconnect_uav"))
    assert a.cfg["uav_link_enabled"] and a.retries == 1
    a.control(dict(cmd="set_uav_config", lidar_backend="pointpillars", lidar_conf=0.6, enabled=False))
    assert a.cfg["uav_conf"] == 0.6 and not a.cfg["uav_detect_enabled"]
    a.control(dict(cmd="coarse", force=True))
    assert a.lock > time.monotonic()
    a.control(dict(cmd="realign"))
    assert a.lock > time.monotonic() + 1


@pytest.mark.parametrize(
    "obj",
    [
        dict(cmd="quit"),
        dict(cmd="set_dog_config", enabled=1),
        dict(cmd="set_dog_config", model="x"),
        dict(cmd="set_uav_config", lidar_conf=0.9),
        dict(cmd="set_stream_budget", stream_hz=float("nan")),
        dict(cmd="set_stream_budget", dog_max_points=-1),
    ],
)
def test_invalid(obj):
    with pytest.raises(ValueError):
        validate_control(obj)


def test_auto_and_queue(monkeypatch):
    async def run():
        monkeypatch.setattr(ssh, "probe", lambda host: None)
        a = Console("127.0.0.1")
        await a.switch("auto", a.host)
        assert a.mode == "demo" and a.message
        q = asyncio.Queue(2)
        a.clients.add(q)
        pts = np.zeros((0, 3))
        for n in range(3):
            a.publish(pts, pts, dict(seq=n))
        assert json.loads(q.get_nowait()[16:])["seq"] == 1
        await a.stop()

    asyncio.run(run())


def mask(op, payload, fin=True):
    data = ws.frame(op, payload)
    header = bytearray(data[: len(data) - len(payload)])
    if not fin:
        header[0] &= 127
    header[1] |= 128
    return bytes(header) + b"abcd" + bytes(v ^ b"abcd"[i % 4] for i, v in enumerate(payload))


async def read(r, op):
    while True:
        a, n = await r.readexactly(2)
        if n >= 126:
            n = int.from_bytes(await r.readexactly(2 if n == 126 else 8), "big")
        body = await r.readexactly(n)
        if a == 128 + op:
            return body


async def exercise(port):
    async def connect(path, extra=""):
        r, w = await asyncio.open_connection("127.0.0.1", port)
        w.write(f"GET {path} HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n{extra}\r\n".encode())
        return r, w, await r.readuntil(b"\r\n\r\n")

    for path in (
        "/",
        "/static/vendor/three.module.js",
        "/meshes/torso.STL",
        "/api/status",
        "/robot_model/X30.urdf",
        "/static/../README.md",
    ):
        r, w, h = await connect(path)
        assert (b"404" if ".." in path else b"200 OK") in h
        if path.endswith("STL"):
            assert b"max-age=3600" in h
        assert await r.read()
        w.close()
    extra = "Connection: Upgrade\r\nUpgrade: websocket\r\nSec-WebSocket-Version: 13\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
    r, w, h = await connect("/ws", extra + "Origin: http://evil.invalid\r\n")
    assert b"101 Switching" not in h
    w.close()
    r, w, h = await connect("/ws", extra)
    assert b"s3pPLMBiTxaQ9kYGzzhZRbK+xOo=" in h
    w.write(mask(1, b'{"cmd":"web_', False) + mask(9, b"ping") + mask(0, b'ping","client_ts":7}'))
    assert await read(r, 10) == b"ping"
    assert json.loads(await read(r, 1)) == {"type": "web_pong", "client_ts": 7}
    for obj in [
        dict(cmd="set_dog_config", enabled=False),
        dict(cmd="set_stream_budget", dog_max_points=0, uav_max_points=0),
    ]:
        w.write(mask(1, json.dumps(obj).encode()))
        assert json.loads(await read(r, 1))["type"] == "ok"
        for _ in range(10):
            data = await read(r, 2)
            magic, n, d, u = ws.HEADER.unpack_from(data)
            assert magic == b"AGW1" and len(data) == 16 + n + 6 * (d + u)
            m = json.loads(data[16 : 16 + n])
            if m["dog_model_state"] == "paused" and ((d, u) == (0, 0) if "dog_max_points" in obj else d > 0):
                break
        else:
            pytest.fail("command not applied")
    w.write(mask(8, b""))
    assert await read(r, 8) == b""
    w.close()


def test_http_ws():
    async def run():
        app = Console("127.0.0.1")
        await app.switch("demo", app.host)
        server = await asyncio.start_server(lambda r, w: ws.handle(r, w, app), "127.0.0.1", 0)
        async with server:
            try:
                await asyncio.wait_for(exercise(server.sockets[0].getsockname()[1]), 6)
            finally:
                await app.stop()

    asyncio.run(run())


def test_onboard_controls(monkeypatch, tmp_path):
    # Exercise the real control and detector worker, substituting only hardware dependencies.
    for name in (
        "rospy",
        "tf2_ros",
        "scipy.spatial.transform",
        "nav_msgs.msg",
        "sensor_msgs.msg",
        "air_ground_core.object_fusion",
        "air_ground_core.registration",
        "air_ground_core.uav_client",
        "onboard_detector",
        "x30_cloud_sender",
    ):
        monkeypatch.setitem(sys.modules, name, MagicMock())
    monkeypatch.setitem(sys.modules, "wire_stream", sys.modules["dog_perception.wire_stream"])
    monkeypatch.setattr(sys, "path", sys.path[:])
    import os

    monkeypatch.setattr(os, "nice", lambda x: 0, raising=False)
    sys.modules["rospy"].is_shutdown.return_value = False
    cls = runpy.run_path(str(ROOT / "remote/x30_joint_perception.py"))["X30JointPerceptionMaster"]
    monkeypatch.setattr(cls, "monitor", lambda self: None)
    a = cls(
        None,
        SimpleNamespace(
            model="pointpillars",
            grid="320",
            fp32=False,
            threads=3,
            dog_disabled=True,
            min_hits=2,
            uav_stationary=False,
            uav_host="localhost",
            uav_port=22,
            uav_user="test",
            uav_key="",
            known_hosts="",
            no_record=True,
            topic="",
            record_dir=tmp_path,
            conf=0.3,
            detect_hz=6,
            pin_cpus="",
            uav_lidar_model="centerpoint",
            uav_conf=0.3,
        ),
    )
    loads = []

    def load(cfg):
        loads.append((threading.current_thread(), cfg))
        return object()

    a.load_detector = load
    thread = threading.Thread(target=a.dog_inference_loop, daemon=True)
    thread.start()
    try:
        for model, grid in [("centerpoint", "320"), ("pointpillars", "256")]:
            a.apply_control(
                dict(cmd="set_dog_config", model=model, grid=grid, enabled=True, record_enabled=True)
            )
            for _ in range(100):
                if a.dog_model_state == "running":
                    break
                time.sleep(0.01)
            assert loads[-1] == (thread, (model, grid, False))
        a.apply_control(dict(cmd="set_dog_config", enabled=False, record_enabled=False))
        assert not a.recorder and a.dog_model_state == "paused"
        a.uav_client = MagicMock()
        a.uav_client.latest.read.return_value.state = "connected"
        a.apply_control(
            dict(cmd="set_uav_config", enabled=False, lidar_backend="pointpillars", lidar_conf=0.42)
        )
        a._ensure_uav_connected(time.monotonic())
        a.uav_client.send.assert_called_once_with(
            dict(
                cmd="set_config",
                enabled=False,
                map_stream=True,
                rgb_stream=False,
                stream_credits=2,
                max_cloud_points=12000,
                lidar_backend="pointpillars",
                lidar_conf=0.42,
            )
        )
        a.apply_control(dict(cmd="set_uav_config", link_enabled=False))
        assert a.uav_client is None
    finally:
        a.running = False
        thread.join(2)


def test_pairing_in_temporary_home(tmp_path, monkeypatch):
    import os, shutil, secrets, subprocess

    if os.name != "posix" or not shutil.which("ssh-keygen"):
        pytest.skip("requires local OpenSSH keygen and POSIX shell")
    secret = secrets.token_urlsafe()
    monkeypatch.setattr(ssh, "KEY", tmp_path / "client" / "id_ed25519_x30")
    remote = tmp_path / "server"
    remote.mkdir()
    original = ssh.run

    def local(args, data=b"", env=None):
        assert all(secret not in a for a in args)
        if args[0] == "ssh-keygen":
            return original(args, data, env)
        if env:
            assert subprocess.check_output([env["SSH_ASKPASS"]], env=env).decode().strip() == secret
            return original(["sh", "-c", args[-1]], data, dict(os.environ, HOME=str(remote)))
        assert args[-1] == "true" and "-i" in args

    monkeypatch.setattr(ssh, "run", local)
    for _ in range(2):
        ssh.setup_ssh_key("127.0.0.1", "ysc", secret)
    assert (remote / ".ssh/authorized_keys").read_bytes().strip() == ssh.KEY.with_suffix(
        ".pub"
    ).read_bytes().strip()


def test_ssh_to_demo_roundtrip(monkeypatch):
    """Replay the actual X30E stdout pipe with an isolated child process."""
    import subprocess

    packet = pack_joint_frame(np.ones((5, 4), np.float32), np.zeros((0, 4), np.float32), {"seq": 9})
    code = """import sys,json
sys.stdout.buffer.write(%r)
sys.stdout.buffer.flush()
assert json.loads(input())=={'cmd':'ack','seq':9}
obj=json.loads(input())
assert obj=={'cmd':'set_dog_config','enabled':False}
sys.stdout.buffer.write(%r)
sys.stdout.buffer.flush()
sys.stdin.read()
""" % (packet, packet)
    children = []

    def launch(*args):
        p = subprocess.Popen([sys.executable, "-c", code], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        children.append(p)
        return p

    monkeypatch.setattr(ssh, "probe", lambda host: 1.2)
    monkeypatch.setattr(ssh, "sync_remote_scripts", lambda *args: None)
    monkeypatch.setattr(ssh, "launch", launch)

    async def run():
        a = Console("127.0.0.1")
        q = asyncio.Queue(2)
        a.clients.add(q)
        try:
            await a.switch("auto", a.host)
            assert a.mode == "ssh"
            data = await asyncio.wait_for(q.get(), 3)
            assert ws.HEADER.unpack_from(data)[2:] == (5, 0)
            assert (await a.control(dict(cmd="set_dog_config", enabled=False)))["type"] == "ok"
            await asyncio.wait_for(q.get(), 3)
            await a.control(dict(cmd="switch_source_mode", mode="demo"))
            assert a.mode == "demo" and children[0].poll() is not None
        finally:
            await a.stop()

    asyncio.run(run())


def test_anchor_and_hold_separation_and_adaptive_scale():
    from air_ground_core.registration import Alignment, RegistrationEngine, yaw_transform

    # 1) Adaptive AGW1 scale beyond +-64m for outdoor separated map sharing
    far_pts = np.array([[120.0, -95.0, 12.0, 10.0]], dtype=np.float32)
    packed = ws.pack_frame(far_pts, far_pts[:0], {"mode": "joint_air_ground"})
    _, jlen, dc, _ = ws.HEADER.unpack_from(packed)
    meta = json.loads(packed[16 : 16 + jlen])
    scale = meta["coord_scale"]
    assert dc == 1 and scale > 0.002
    qx, qy, qz = struct.unpack_from("<3h", packed, 16 + jlen)
    assert abs(qx * scale - 120.0) < 0.02 and abs(qy * scale + 95.0) < 0.02

    # 2) Anchor-and-Hold across non-overlapping separation, packet jitter, and outlier rejection
    results = [
        Alignment(yaw_transform(2.0, -3.0, yaw_deg=90.0), 0.03, 0.55, 1e-4),
        None,  # Separated / non-overlapping FOV -> must hold anchor in ANCHORED state!
        Alignment(yaw_transform(12.0, 8.0, yaw_deg=-40.0), 0.04, 0.52, 1e-4),  # Symmetric outlier jump -> reject!
        Alignment(yaw_transform(2.15, -2.92, yaw_deg=91.0), 0.035, 0.58, 1e-4),  # Valid reunion -> refine!
    ]

    class StubRef:
        ready = True

    class StubMatcher:
        def align(self, reference, source, initial=None, **kw):
            return results.pop(0)

    eng = RegistrationEngine(reference=StubRef(), matcher=StubMatcher())
    try:
        meta_frame = {
            "registration_cloud": True,
            "pose": {"floor_valid": True},
            "odom": {
                "valid": True,
                "degenerated": False,
                "reset_id": 0,
                "pos_m": [0.0, 0.0, 0.0],
                "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
                "body_from_ground_frame": np.eye(4).tolist(),
            },
        }
        pts = np.ones((40, 4), dtype=np.float32)
        for idx in range(3):
            f = SimpleNamespace(value=pts, metadata=meta_frame, capture_monotonic=1.0 + idx * 0.1)
            eng.add_uav(f, 1.0 + idx * 0.1)
        for _ in range(50):
            eng.tick(1.3)
            if eng.state == "LOCKED":
                break
            time.sleep(0.01)
        assert eng.state == "LOCKED" and eng.anchored

        # Separation: UAV moves 25m away with zero overlap (matcher returns None)
        sep_meta = json.loads(json.dumps(meta_frame))
        sep_meta["odom"]["pos_m"] = [25.0, -10.0, 4.0]
        eng.add_uav(SimpleNamespace(value=pts, metadata=sep_meta, capture_monotonic=3.0), 3.0)
        for _ in range(50):
            eng.tick(3.1)
            if eng.future is None:
                break
            time.sleep(0.01)
        assert eng.state == "ANCHORED" and eng.is_aligned and eng.world_from_ground() is not None

        # Packet jitter (>0.65s gap) must NOT clear anchored matrix
        eng.tick(4.5)
        assert eng.state == "ANCHORED" and eng.alignment is not None

        # Symmetric jump outlier must be rejected, preserving the original anchor near (2, -3)
        eng.add_uav(SimpleNamespace(value=pts, metadata=sep_meta, capture_monotonic=5.0), 5.0)
        for _ in range(50):
            eng.tick(6.5)
            if eng.future is None and eng.last_start >= 5.0:
                break
            time.sleep(0.01)
        assert eng.state == "ANCHORED" and abs(eng.alignment.matrix[0, 3] - 2.0) < 0.1

        # Valid opportunistic reunion smoothly refines anchor and returns to LOCKED
        sep_meta["odom"]["pos_m"] = [26.5, -10.0, 4.0]
        eng.add_uav(SimpleNamespace(value=pts, metadata=sep_meta, capture_monotonic=8.5), 8.5)
        for _ in range(50):
            eng.tick(8.6)
            if eng.future is None and eng.last_start >= 8.5:
                break
            time.sleep(0.01)
        assert eng.state == "LOCKED" and eng.opportunistic_updates == 1
    finally:
        eng.close()


def test_synchronized_dataset_recorder_and_safe_pull(tmp_path):
    import tarfile
    from dog_perception.dataset_recorder import DogDatasetRecorder, pack_tbin_lz4, unpack_tbin_lz4

    # 1) Control validation for set_dataset_record
    assert validate_control(dict(cmd="set_dataset_record", active=True, tag="exp_01", save_images=True)) == dict(
        cmd="set_dataset_record", active=True, tag="exp_01", save_images=True
    )
    with pytest.raises(ValueError):
        validate_control(dict(cmd="set_dataset_record", active=True, tag="../escape"))

    # 2) Lossless AGPC transposed float32 LZ4 roundtrip
    pts5 = np.random.default_rng(7).normal(size=(256, 5)).astype(np.float32)
    pts5[:, 4] = np.linspace(0.0, 0.098, 256, dtype=np.float32)
    assert np.array_equal(unpack_tbin_lz4(pack_tbin_lz4(pts5)), pts5)
    assert unpack_tbin_lz4(pack_tbin_lz4(np.empty((0, 5), dtype=np.float32))).shape == (0, 5)

    # 3) Two-phase synchronized barrier (arm -> gated -> open_gate -> recording -> stop)
    rec_root = tmp_path / "remote_dog"
    rec = DogDatasetRecorder(base_dir=rec_root, min_free_gb=0.01)
    sid = "20261219_183000_exp01"
    st_arm = rec.arm(sid, save_images=False, calibration_info={"tf_static": {"base_link->lidar_link": {}}})
    assert st_arm["state"] == "arming" and not st_arm["gate_open"]

    # Gated calls before open_gate must NOT write frames
    rec.record_lidar_frame(pts5, {"scan_end_ns": 100})
    rec.record_imu(100, 100, (0, 0, 0, 1), (0.1, 0.2, 0.3), (0, 0, 9.8))

    assert rec.open_gate({"start_wall_ns": 123456789, "start_mono_ns": 987654}, uav_rtt_ms=3.2)
    rec.record_clock_pong(123456900, 987900, 123456850, 3.1)
    rec.record_imu(200, 200, (0, 0, 0, 1), (0.01, -0.02, 0.03), (0.0, 0.1, 9.81))
    rec.record_odom_sample("leg_odom", 210, 1.0, (1.0, 2.0, 0.48), (0, 0, 0, 1), (0.3, 0, 0), (0, 0, 0.05))
    rec.record_lidar_frame(
        pts5,
        {
            "scan_base_ns": 100_000_000,
            "scan_end_ns": 200_000_000,
            "pose_valid": True,
            "online_dog_detection": {"enabled": True, "raw_boxes_base": [[2.0, 0.5, 0.8, 0.6, 0.6, 1.7, 0.0, 0.91]]},
        },
    )
    st_done = rec.stop()
    assert st_done["state"] == "idle" and st_done["frames"] == 1 and st_done["imu_count"] == 1

    # Also build a matching uav_p450 folder and test tar stream extraction + .bin unpacking
    uav_dir = tmp_path / "remote_uav" / sid / "uav_p450"
    (uav_dir / "raw_clouds").mkdir(parents=True)
    (uav_dir / "deskewed_clouds").mkdir(parents=True)
    (uav_dir / "raw_clouds" / "000000.tbin.lz4").write_bytes(pack_tbin_lz4(pts5))
    (uav_dir / "deskewed_clouds" / "000000.tbin.lz4").write_bytes(pack_tbin_lz4(pts5[:, :4]))

    pull_dest = tmp_path / "pulled" / sid
    for src_parent, sub in ((rec_root / sid, "dog_x30"), (uav_dir.parent, "uav_p450")):
        buf = io.BytesIO()
        with tarfile.open(fileobj=buf, mode="w") as tf:
            tf.add(str(src_parent / sub), arcname=sub)
        buf.seek(0)
        assert ssh.safe_extract_tar_stream(buf, pull_dest) > 0

    # Reject path traversal inside malicious tar streams
    bad_buf = io.BytesIO()
    with tarfile.open(fileobj=bad_buf, mode="w") as tf:
        ti = tarfile.TarInfo(name="../evil.txt")
        ti.size = 4
        tf.addfile(ti, io.BytesIO(b"nope"))
    bad_buf.seek(0)
    with pytest.raises(ValueError):
        ssh.safe_extract_tar_stream(bad_buf, pull_dest)

    counts = ssh.unpack_session_clouds(pull_dest)
    assert counts == {"dog_clouds": 1, "uav_raw_clouds": 1, "uav_deskewed_clouds": 1}
    dog_xyzi = np.fromfile(str(pull_dest / "dog_x30/clouds_xyzi_bin/000000.bin"), dtype="<f4").reshape(-1, 4)
    dog_xyzit = np.fromfile(str(pull_dest / "dog_x30/clouds_xyzit_bin/000000.bin"), dtype="<f4").reshape(-1, 5)
    uav_desk = np.fromfile(str(pull_dest / "uav_p450/deskewed_clouds_xyzi_bin/000000.bin"), dtype="<f4").reshape(-1, 4)
    assert np.array_equal(dog_xyzi, pts5[:, :4])
    assert np.array_equal(dog_xyzit, pts5)
    assert np.array_equal(uav_desk, pts5[:, :4])

    # 4) Verify DatasetPlayer synchronized 3D replay & seek/step controls
    from web_console.dataset_player import DatasetPlayer, discover_local_sessions

    (pull_dest / "uav_p450" / "frames.jsonl").write_text(
        json.dumps(
            {
                "frame_idx": 0,
                "point_stamp_ns": 123456850,
                "uav_wall_ns": 123456850,
                "deskewed_cloud_file": "deskewed_clouds/000000.tbin.lz4",
                "online_detections": {"enabled": True, "lidar_backend": "centerpoint", "lidar_infer_ms": 95.0},
            }
        )
        + "\n",
        encoding="utf-8",
    )
    found = discover_local_sessions([pull_dest.parent])
    assert len(found) == 1 and found[0]["session_id"] == sid
    player = DatasetPlayer(pull_dest)
    d_pts, u_pts, rep_meta = player.frame()
    assert len(d_pts) == 256 and rep_meta["replay"]["total_frames"] == 1
    player.apply_replay_control({"play": False, "seek": 0})
    assert not player.playing and player.cursor_idx == 0
