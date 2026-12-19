"""Asynchronous lossless onboard dataset recorder for JueYing X30 (Ubuntu 20.04 Python 3.8+).

Implements a two-phase synchronized start barrier (arm -> open_gate) with AMOV P450 so both
platforms begin recording onto their local NVMe SSDs on the exact same session_id within milliseconds.
"""

from datetime import datetime
import json
import os
from pathlib import Path
import queue
import re
import shutil
import struct
import threading
import time

try:
    import cv2
except ImportError:
    cv2 = None
import lz4.frame
import numpy as np

TBIN_MAGIC = b"AGPC"
TBIN_HEADER = struct.Struct("<4sIII")  # magic, rows(N), cols(C), flags(1=transposed_f32)
SAFE_SESSION_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,79}$")
SAFE_TAG_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,39}$")


def _json_default(obj):
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, np.generic):
        return obj.item()
    raise TypeError("Object of type %s is not JSON serializable" % type(obj).__name__)


def pack_tbin_lz4(points_f32: np.ndarray) -> bytes:
    """Losslessly compress an (N, C) float32 point array via byte-plane transposition + LZ4."""
    arr = np.ascontiguousarray(points_f32, dtype="<f4")
    if arr.ndim != 2:
        raise ValueError("Expected 2D float32 array, got shape=%r" % (arr.shape,))
    n_pts, n_cols = arr.shape
    if n_pts == 0:
        comp = lz4.frame.compress(b"")
    else:
        raw_u8 = arr.view(np.uint8).reshape(n_pts, n_cols * 4)
        transposed = np.ascontiguousarray(raw_u8.T)
        comp = lz4.frame.compress(transposed.tobytes())
    return TBIN_HEADER.pack(TBIN_MAGIC, n_pts, n_cols, 1) + comp


def unpack_tbin_lz4(blob: bytes) -> np.ndarray:
    """Decompress a .tbin.lz4 blob back to an exact (N, C) float32 numpy array."""
    if len(blob) < TBIN_HEADER.size:
        raise ValueError("Truncated TBIN header")
    magic, n_pts, n_cols, flags = TBIN_HEADER.unpack_from(blob)
    if magic != TBIN_MAGIC or flags != 1 or n_cols < 3 or n_cols > 16:
        raise ValueError("Invalid TBIN header: magic=%r, cols=%d, flags=%d" % (magic, n_cols, flags))
    raw = lz4.frame.decompress(blob[TBIN_HEADER.size :])
    if n_pts == 0:
        return np.empty((0, n_cols), dtype=np.float32)
    expected = n_pts * n_cols * 4
    if len(raw) != expected:
        raise ValueError("TBIN size mismatch: got %d, expected %d" % (len(raw), expected))
    cols = np.frombuffer(raw, dtype=np.uint8).reshape(n_cols * 4, n_pts)
    return np.ascontiguousarray(cols.T).view("<f4").reshape(n_pts, n_cols).astype(np.float32, copy=False)


def ros_image_to_cv2(msg):
    """Convert a ROS 1 sensor_msgs/Image into a cv2-encodable uint8 ndarray without cv_bridge."""
    h = int(getattr(msg, "height", 0))
    w = int(getattr(msg, "width", 0))
    step = int(getattr(msg, "step", 0))
    enc = str(getattr(msg, "encoding", "")).lower()
    raw = getattr(msg, "data", b"")
    if h <= 0 or w <= 0 or not raw:
        return None
    buf = np.frombuffer(raw, dtype=np.uint8)
    if enc in ("mono8", "8uc1", "bayer_rggb8", "bayer_bggr8"):
        row_stride = step if step >= w else w
        if len(buf) < (h - 1) * row_stride + w:
            return None
        arr = np.ndarray((h, w), dtype=np.uint8, buffer=buf, strides=(row_stride, 1))
        return np.ascontiguousarray(arr)
    if enc in ("bgr8", "8uc3", "rgb8"):
        row_stride = step if step >= w * 3 else w * 3
        if len(buf) < (h - 1) * row_stride + w * 3:
            return None
        arr = np.ascontiguousarray(np.ndarray((h, w, 3), dtype=np.uint8, buffer=buf, strides=(row_stride, 3)))
        if enc == "rgb8":
            return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR) if cv2 is not None else arr[:, :, ::-1].copy()
        return arr
    if enc in ("bgra8", "8uc4", "rgba8"):
        row_stride = step if step >= w * 4 else w * 4
        if len(buf) < (h - 1) * row_stride + w * 4:
            return None
        arr = np.ascontiguousarray(np.ndarray((h, w, 4), dtype=np.uint8, buffer=buf, strides=(row_stride, 4)))
        if cv2 is None:
            return arr[:, :, 2::-1].copy() if enc == "rgba8" else arr[:, :, :3].copy()
        code = cv2.COLOR_RGBA2BGR if enc == "rgba8" else cv2.COLOR_BGRA2BGR
        return cv2.cvtColor(arr, code)
    if enc in ("mono16", "16uc1"):
        row_stride = step if step >= w * 2 else w * 2
        if len(buf) < (h - 1) * row_stride + w * 2:
            return None
        arr16 = np.ndarray((h, w), dtype="<u2", buffer=buf, strides=(row_stride, 2))
        return np.ascontiguousarray((arr16 >> 8).astype(np.uint8))
    return None


class DogDatasetRecorder:
    def __init__(self, base_dir="/home/ysc/dog_with_amov_data/datasets", min_free_gb=15.0):
        self.base_dir = Path(base_dir)
        self.min_free_bytes = int(float(min_free_gb) * (1024 ** 3))
        self._lock = threading.RLock()
        self.state = "idle"  # idle | arming | recording | error
        self.gate_open = False
        self.session_id = ""
        self.session_dir = None
        self.save_images = True
        self.image_interval_s = 0.20  # 5 Hz visual reference
        self._last_image_mono = -1e9
        self._last_js_mono = -1e9
        self._last_leg_odom_mono = -1e9
        self._last_odom_mono = -1e9
        self.armed_mono = 0.0
        self.handshake_ms = 0.0
        self._queue = None
        self._thread = None
        self._stop_evt = threading.Event()

        self.start_wall_ns = 0
        self.start_mono_ns = 0
        self.uav_start_wall_ns = 0
        self.frames_written = 0
        self.imu_written = 0
        self.kin_written = 0
        self.images_written = 0
        self.bytes_written = 0
        self.dropped_items = 0
        self.last_error = ""

    def free_gb(self) -> float:
        target = self.base_dir if self.base_dir.exists() else self.base_dir.parent
        try:
            usage = shutil.disk_usage(str(target))
            return round(usage.free / (1024 ** 3), 2)
        except OSError:
            return 0.0

    def status_dict(self) -> dict:
        with self._lock:
            return dict(
                state=self.state,
                gate_open=bool(self.gate_open),
                session_id=self.session_id,
                save_images=bool(self.save_images),
                handshake_ms=self.handshake_ms,
                start_wall_ns=self.start_wall_ns,
                start_mono_ns=self.start_mono_ns,
                uav_start_wall_ns=self.uav_start_wall_ns,
                frames=self.frames_written,
                imu_count=self.imu_written,
                kin_count=self.kin_written,
                images=self.images_written,
                bytes=self.bytes_written,
                dropped=self.dropped_items,
                free_gb=self.free_gb(),
                error=self.last_error,
            )

    def arm(self, session_id: str, save_images: bool = True, calibration_info: dict = None) -> dict:
        if not SAFE_SESSION_RE.fullmatch(session_id or ""):
            raise ValueError("无效的采集会话编号: %r" % (session_id,))
        self.stop()
        self.base_dir.mkdir(parents=True, exist_ok=True)
        if shutil.disk_usage(str(self.base_dir)).free < self.min_free_bytes:
            with self._lock:
                self.state = "error"
                self.last_error = "机器狗 SSD 剩余空间低于 15 GiB 安全阈值"
            raise OSError(self.last_error)

        sdir = self.base_dir / session_id / "dog_x30"
        (sdir / "clouds").mkdir(parents=True, exist_ok=True)
        if save_images:
            (sdir / "images").mkdir(parents=True, exist_ok=True)

        calib_payload = {
            "platform": "DEEP_Robotics_JueYing_X30",
            "captured_at": datetime.now().isoformat(),
            "lidar_topic": "/lidar_points",
            "imu_topic": "/imu/data",
            "leg_odom_topic": "/leg_odom",
            "odom_topic": "/odom",
            "camera_image_topic": "/camera/left/rect/image",
            "unified_world_frame": "map",
        }
        if calibration_info:
            calib_payload.update(calibration_info)
        cal_bytes = json.dumps(calib_payload, indent=2, ensure_ascii=False, default=_json_default).encode("utf-8")
        (sdir / "calibration.json").write_bytes(cal_bytes)

        with self._lock:
            self.session_id = session_id
            self.session_dir = sdir
            self.save_images = bool(save_images)
            self._last_image_mono = -1e9
            self._last_js_mono = -1e9
            self._last_leg_odom_mono = -1e9
            self._last_odom_mono = -1e9
            self.armed_mono = time.monotonic()
            self.handshake_ms = 0.0
            self.start_wall_ns = 0
            self.start_mono_ns = 0
            self.uav_start_wall_ns = 0
            self.frames_written = 0
            self.imu_written = 0
            self.kin_written = 0
            self.images_written = 0
            self.bytes_written = len(cal_bytes)
            self.dropped_items = 0
            self.last_error = ""
            self._stop_evt.clear()
            self._queue = queue.Queue(maxsize=400)
            self.gate_open = False
            self.state = "arming"
            self._thread = threading.Thread(
                target=self._writer_loop, args=(sdir,), daemon=True, name="DogDatasetWriter"
            )
            self._thread.start()

        self._enqueue_raw(
            (
                "clock",
                {
                    "event": "armed_waiting_uav",
                    "session_id": session_id,
                    "dog_wall_ns": time.time_ns(),
                    "dog_mono_ns": time.monotonic_ns(),
                },
            )
        )
        return self.status_dict()

    def open_gate(self, uav_status: dict, uav_rtt_ms=None) -> bool:
        with self._lock:
            if self.state != "arming":
                return False
            self.start_wall_ns = time.time_ns()
            self.start_mono_ns = time.monotonic_ns()
            self.uav_start_wall_ns = int(uav_status.get("start_wall_ns") or 0)
            self.handshake_ms = round((time.monotonic() - self.armed_mono) * 1000.0, 2)
            self.gate_open = True
            self.state = "recording"
            sid = self.session_id
            sw_ns = self.start_wall_ns
            sm_ns = self.start_mono_ns
            hs_ms = self.handshake_ms

        self._enqueue_raw(
            (
                "clock",
                {
                    "event": "sync_gate_opened",
                    "session_id": sid,
                    "dog_wall_ns": sw_ns,
                    "dog_mono_ns": sm_ns,
                    "uav_start_wall_ns": int(uav_status.get("start_wall_ns") or 0),
                    "uav_start_mono_ns": int(uav_status.get("start_mono_ns") or 0),
                    "handshake_ms": hs_ms,
                    "uav_rtt_ms": round(float(uav_rtt_ms), 2) if uav_rtt_ms is not None else None,
                },
            )
        )
        return True

    def abort(self, reason: str) -> dict:
        with self._lock:
            sdir = self.session_dir
            frames = self.frames_written
            self.gate_open = False
            self.state = "error"
            self.last_error = str(reason)[:240]
            th = self._thread
            self._thread = None
            self._stop_evt.set()
        if th is not None:
            th.join(timeout=4.0)
        if sdir is not None and frames == 0:
            try:
                shutil.rmtree(str(sdir.parent), ignore_errors=True)
            except Exception:
                pass
        return self.status_dict()

    def stop(self) -> dict:
        with self._lock:
            already_idle = self.state in ("idle", "error") and self._thread is None
            if not already_idle:
                was_recording = self.state == "recording"
                self.gate_open = False
                th = self._thread
                self._thread = None
                if was_recording and self._queue is not None:
                    try:
                        self._queue.put_nowait(
                            (
                                "clock",
                                {
                                    "event": "stop",
                                    "dog_wall_ns": time.time_ns(),
                                    "dog_mono_ns": time.monotonic_ns(),
                                },
                            )
                        )
                    except queue.Full:
                        pass
                self._stop_evt.set()
            else:
                th = None
        if already_idle:
            return self.status_dict()
        if th is not None:
            th.join(timeout=8.0)
        with self._lock:
            if self.state != "error":
                self.state = "idle"
        return self.status_dict()

    def _enqueue_raw(self, item):
        q = self._queue
        if q is None:
            return
        try:
            q.put_nowait(item)
        except queue.Full:
            with self._lock:
                self.dropped_items += 1

    def _enqueue_gated(self, item):
        if not self.gate_open:
            return
        self._enqueue_raw(item)

    def record_clock_pong(self, dog_wall_ns: int, dog_mono_ns: int, uav_wall_ns: int, rtt_ms: float):
        if self.state not in ("arming", "recording"):
            return
        self._enqueue_raw(
            (
                "clock",
                {
                    "event": "pong",
                    "dog_wall_ns": int(dog_wall_ns),
                    "dog_mono_ns": int(dog_mono_ns),
                    "uav_wall_ns": int(uav_wall_ns),
                    "rtt_ms": round(float(rtt_ms), 3) if rtt_ms is not None else None,
                },
            )
        )

    def record_imu(self, stamp_ns: int, mono_ns: int, quat_xyzw, gyro_xyz, acc_xyz):
        if not self.gate_open:
            return
        self._enqueue_gated(("imu", (int(stamp_ns), int(mono_ns), quat_xyzw, gyro_xyz, acc_xyz)))

    def record_odom_sample(self, kind: str, stamp_ns: int, mono_s: float, pos_xyz, quat_xyzw, lin_vel, ang_vel):
        if not self.gate_open:
            return
        if kind == "leg_odom":
            if mono_s - self._last_leg_odom_mono < 0.008:  # cap ~125 Hz
                return
            self._last_leg_odom_mono = mono_s
        else:
            if mono_s - self._last_odom_mono < 0.008:
                return
            self._last_odom_mono = mono_s
        self._enqueue_gated(
            (
                "kin",
                {
                    "type": kind,
                    "stamp_ns": int(stamp_ns),
                    "dog_mono_ns": int(round(mono_s * 1e9)),
                    "pos": [round(float(v), 6) for v in pos_xyz],
                    "quat_xyzw": [round(float(v), 7) for v in quat_xyzw],
                    "lin_vel": [round(float(v), 5) for v in lin_vel],
                    "ang_vel": [round(float(v), 5) for v in ang_vel],
                },
            )
        )

    def record_joint_states(self, stamp_ns: int, mono_s: float, names, positions, velocities, efforts):
        if not self.gate_open or (mono_s - self._last_js_mono) < 0.038:  # ~25 Hz
            return
        self._last_js_mono = mono_s
        self._enqueue_gated(
            (
                "kin",
                {
                    "type": "joint_states",
                    "stamp_ns": int(stamp_ns),
                    "dog_mono_ns": int(round(mono_s * 1e9)),
                    "name": list(names),
                    "pos": [round(float(v), 5) for v in positions],
                    "vel": [round(float(v), 5) for v in velocities],
                    "effort": [round(float(v), 4) for v in efforts],
                },
            )
        )

    def record_aux_event(self, event_type: str, data_dict: dict):
        if not self.gate_open:
            return
        payload = {"type": event_type, "dog_mono_ns": time.monotonic_ns(), "dog_wall_ns": time.time_ns()}
        payload.update(data_dict)
        self._enqueue_gated(("kin", payload))

    def wants_image_now(self, mono_s: float) -> bool:
        return bool(self.gate_open and self.save_images and (mono_s - self._last_image_mono >= self.image_interval_s))

    def record_camera_image(self, cv_img: np.ndarray, stamp_ns: int, mono_s: float, encoding: str):
        if not self.wants_image_now(mono_s) or cv_img is None:
            return
        self._last_image_mono = mono_s
        self._enqueue_gated(
            ("img", (cv_img.copy(), int(stamp_ns), int(round(mono_s * 1e9)), str(encoding)))
        )

    def record_lidar_frame(self, points_5d: np.ndarray, frame_meta: dict):
        if not self.gate_open:
            return
        pts_copy = np.array(points_5d, dtype=np.float32, copy=True)
        self._enqueue_gated(("scan", (pts_copy, time.time_ns(), time.monotonic_ns(), frame_meta)))

    def _writer_loop(self, sdir: Path):
        try:
            os.nice(10)
        except Exception:
            pass
        imu_fp = (sdir / "imu.csv").open("w", encoding="utf-8", buffering=65536)
        kin_fp = (sdir / "kinematics.jsonl").open("w", encoding="utf-8", buffering=32768)
        frames_fp = (sdir / "frames.jsonl").open("w", encoding="utf-8", buffering=1)
        cam_fp = (sdir / "camera_frames.jsonl").open("w", encoding="utf-8", buffering=1)
        clk_fp = (sdir / "clock_sync.jsonl").open("w", encoding="utf-8", buffering=1)
        imu_fp.write("stamp_ns,recv_mono_ns,qx,qy,qz,qw,gx,gy,gz,ax,ay,az\n")

        q = self._queue
        frame_idx = 0
        img_idx = 0
        check_counter = 0

        try:
            while not self._stop_evt.is_set() or (q is not None and not q.empty()):
                try:
                    kind, payload = q.get(timeout=0.15)
                except queue.Empty:
                    continue

                check_counter += 1
                if (check_counter & 127) == 0:
                    if shutil.disk_usage(str(sdir)).free < self.min_free_bytes:
                        with self._lock:
                            self.last_error = "机器狗磁盘空间不足 15 GiB，已自动保护停止"
                            self.gate_open = False
                            self.state = "error"
                        break

                if kind == "clock":
                    line = json.dumps(payload, separators=(",", ":"), ensure_ascii=False, default=_json_default) + "\n"
                    clk_fp.write(line)
                    with self._lock:
                        self.bytes_written += len(line)
                elif kind == "imu":
                    st_ns, mono_ns, qt, g, a = payload
                    line = (
                        "%d,%d,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.6f,%.6f,%.6f\n"
                        % (st_ns, mono_ns, qt[0], qt[1], qt[2], qt[3], g[0], g[1], g[2], a[0], a[1], a[2])
                    )
                    imu_fp.write(line)
                    with self._lock:
                        self.imu_written += 1
                        self.bytes_written += len(line)
                elif kind == "kin":
                    line = json.dumps(payload, separators=(",", ":"), ensure_ascii=False, default=_json_default) + "\n"
                    kin_fp.write(line)
                    with self._lock:
                        self.kin_written += 1
                        self.bytes_written += len(line)
                elif kind == "img":
                    if cv2 is None:
                        continue
                    cv_img, st_ns, mono_ns, enc = payload
                    ok, jpg = cv2.imencode(".jpg", cv_img, [cv2.IMWRITE_JPEG_QUALITY, 82])
                    if ok:
                        rel_img = "images/%06d.jpg" % img_idx
                        jpg_bytes = jpg.tobytes()
                        (sdir / rel_img).write_bytes(jpg_bytes)
                        rec_line = (
                            json.dumps(
                                {
                                    "image_idx": img_idx,
                                    "stamp_ns": st_ns,
                                    "dog_mono_ns": mono_ns,
                                    "encoding": enc,
                                    "shape": list(cv_img.shape),
                                    "file": rel_img,
                                },
                                separators=(",", ":"),
                                ensure_ascii=False,
                            )
                            + "\n"
                        )
                        cam_fp.write(rec_line)
                        img_idx += 1
                        with self._lock:
                            self.images_written += 1
                            self.bytes_written += len(jpg_bytes) + len(rec_line)
                elif kind == "scan":
                    pts_5d, wall_ns, mono_ns, fmeta = payload
                    rel_cloud = "clouds/%06d.tbin.lz4" % frame_idx
                    blob = pack_tbin_lz4(pts_5d)
                    (sdir / rel_cloud).write_bytes(blob)
                    rec = {
                        "frame_idx": frame_idx,
                        "dog_wall_ns": wall_ns,
                        "dog_mono_ns": mono_ns,
                        "cloud_file": rel_cloud,
                        "points_count": int(len(pts_5d)),
                    }
                    rec.update(fmeta)
                    f_line = (
                        json.dumps(
                            rec,
                            separators=(",", ":"),
                            ensure_ascii=False,
                            allow_nan=False,
                            default=_json_default,
                        )
                        + "\n"
                    )
                    frames_fp.write(f_line)
                    frame_idx += 1
                    with self._lock:
                        self.frames_written += 1
                        self.bytes_written += len(blob) + len(f_line)
        except Exception as exc:
            with self._lock:
                self.last_error = str(exc)[:240]
                self.gate_open = False
                self.state = "error"
        finally:
            for fp in (imu_fp, kin_fp, frames_fp, cam_fp, clk_fp):
                try:
                    fp.flush()
                    fp.close()
                except Exception:
                    pass
            if sdir.is_dir():
                manifest = {
                    "schema_version": 1,
                    "platform": "DEEP_Robotics_X30",
                    "session_id": self.session_id,
                    "start_wall_ns": self.start_wall_ns,
                    "start_mono_ns": self.start_mono_ns,
                    "uav_start_wall_ns": self.uav_start_wall_ns,
                    "handshake_ms": self.handshake_ms,
                    "stop_wall_ns": time.time_ns(),
                    "stop_mono_ns": time.monotonic_ns(),
                    "frames_written": self.frames_written,
                    "imu_written": self.imu_written,
                    "kinematics_written": self.kin_written,
                    "images_written": self.images_written,
                    "bytes_written": self.bytes_written,
                    "dropped_items": self.dropped_items,
                    "cloud_encoding": "AGPC_transposed_float32_lz4",
                    "cloud_columns": ["x", "y", "z", "intensity", "offset_time_s"],
                    "error": self.last_error,
                }
                try:
                    (sdir / "manifest.json").write_text(
                        json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8"
                    )
                except Exception:
                    pass
