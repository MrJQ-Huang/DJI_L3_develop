"""Asynchronous lossless onboard dataset recorder for AMOV P450 (Jetson Orin NX NVMe SSD).

Saves per-point time-preserved raw Livox scans, FAST-LIO deskewed ground clouds,
200Hz raw IMU, FAST-LIO 6DoF odometry, 5Hz reference RGB JPEG images, calibration
snapshots, and layered online 2D/3D detection outputs for offline SLAM & 3D perception.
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

import cv2
import lz4.frame
import numpy as np

TBIN_MAGIC = b"AGPC"
TBIN_HEADER = struct.Struct("<4sIII")  # magic, rows(N), cols(C), flags(1=transposed_f32)
SAFE_SESSION_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,79}$")


def _json_default(obj):
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, np.generic):
        return obj.item()
    raise TypeError(f"Object of type {type(obj).__name__} is not JSON serializable")


def pack_tbin_lz4(points_f32: np.ndarray) -> bytes:
    """Losslessly compress an (N, C) float32 point array via byte-plane transposition + LZ4."""
    arr = np.ascontiguousarray(points_f32, dtype="<f4")
    if arr.ndim != 2:
        raise ValueError(f"Expected 2D float32 array, got shape={arr.shape}")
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
        raise ValueError(f"Invalid TBIN header: magic={magic!r}, cols={n_cols}, flags={flags}")
    raw = lz4.frame.decompress(blob[TBIN_HEADER.size :])
    if n_pts == 0:
        return np.empty((0, n_cols), dtype=np.float32)
    expected = n_pts * n_cols * 4
    if len(raw) != expected:
        raise ValueError(f"TBIN size mismatch: got {len(raw)}, expected {expected}")
    cols = np.frombuffer(raw, dtype=np.uint8).reshape(n_cols * 4, n_pts)
    return np.ascontiguousarray(cols.T).view("<f4").reshape(n_pts, n_cols).astype(np.float32, copy=False)


class UavDatasetRecorder:
    def __init__(self, base_dir="/home/amov/MrJQ_develop/datasets", min_free_gb=15.0):
        self.base_dir = Path(base_dir)
        self.min_free_bytes = int(float(min_free_gb) * (1024**3))
        self._lock = threading.RLock()
        self.active = False
        self.session_id = ""
        self.session_dir = None
        self.save_images = True
        self.image_interval_s = 0.20  # 5 Hz visual reference
        self._last_image_mono = -1e9
        self._queue = None
        self._thread = None
        self._stop_evt = threading.Event()

        self.start_wall_ns = 0
        self.start_mono_ns = 0
        self.frames_written = 0
        self.imu_written = 0
        self.odom_written = 0
        self.images_written = 0
        self.bytes_written = 0
        self.dropped_items = 0
        self.last_error = ""

    def free_gb(self) -> float:
        target = self.base_dir if self.base_dir.exists() else self.base_dir.parent
        try:
            usage = shutil.disk_usage(str(target))
            return round(usage.free / (1024**3), 2)
        except OSError:
            return 0.0

    def status_dict(self, state_override=None) -> dict:
        with self._lock:
            st = state_override or ("recording" if self.active else ("error" if self.last_error else "idle"))
            return dict(
                state=st,
                session_id=self.session_id,
                start_wall_ns=self.start_wall_ns,
                start_mono_ns=self.start_mono_ns,
                frames=self.frames_written,
                imu_count=self.imu_written,
                odom_count=self.odom_written,
                images=self.images_written,
                bytes=self.bytes_written,
                dropped=self.dropped_items,
                free_gb=self.free_gb(),
                error=self.last_error,
            )

    def start(self, session_id: str, save_images: bool = True, calib_dir: Path = None, camera_info=None, extrinsics=None):
        if not SAFE_SESSION_RE.fullmatch(session_id or ""):
            raise ValueError(f"Invalid session_id: {session_id!r}")
        self.stop()
        self.base_dir.mkdir(parents=True, exist_ok=True)
        if shutil.disk_usage(str(self.base_dir)).free < self.min_free_bytes:
            raise OSError("无人机 SSD 剩余空间低于 15 GiB 安全阈值")

        sdir = self.base_dir / session_id / "uav_p450"
        (sdir / "raw_clouds").mkdir(parents=True, exist_ok=True)
        (sdir / "deskewed_clouds").mkdir(parents=True, exist_ok=True)
        if save_images:
            (sdir / "images").mkdir(parents=True, exist_ok=True)

        # Snapshot calibration files and camera intrinsics
        calib_snap = {
            "platform": "AMOV_P450_Orin_NX",
            "captured_at": datetime.now().isoformat(),
            "imu_topic": "/livox/imu",
            "imu_frame": "livox_frame (native Mid-360 IMU frame paired with fastlio_mid360.yaml)",
            "lidar_to_camera_extrinsics": extrinsics,
            "camera_info": None,
            "fastlio_mid360_yaml": None,
        }
        if camera_info is not None:
            calib_snap["camera_info"] = {
                "frame_id": getattr(getattr(camera_info, "header", None), "frame_id", ""),
                "width": int(getattr(camera_info, "width", 0)),
                "height": int(getattr(camera_info, "height", 0)),
                "distortion_model": str(getattr(camera_info, "distortion_model", "")),
                "k": [float(v) for v in getattr(camera_info, "k", [])],
                "d": [float(v) for v in getattr(camera_info, "d", [])],
                "r": [float(v) for v in getattr(camera_info, "r", [])],
                "p": [float(v) for v in getattr(camera_info, "p", [])],
            }
        if calib_dir is not None:
            fl_yaml = Path(calib_dir) / "fastlio_mid360.yaml"
            if fl_yaml.is_file():
                calib_snap["fastlio_mid360_yaml"] = fl_yaml.read_text(encoding="utf-8", errors="replace")
        cal_bytes = json.dumps(calib_snap, indent=2, ensure_ascii=False).encode("utf-8")
        (sdir / "calibration.json").write_bytes(cal_bytes)

        with self._lock:
            self.session_id = session_id
            self.session_dir = sdir
            self.save_images = bool(save_images)
            self._last_image_mono = -1e9
            self.start_wall_ns = time.time_ns()
            self.start_mono_ns = time.monotonic_ns()
            self.frames_written = 0
            self.imu_written = 0
            self.odom_written = 0
            self.images_written = 0
            self.bytes_written = len(cal_bytes)
            self.dropped_items = 0
            self.last_error = ""
            self._stop_evt.clear()
            self._queue = queue.Queue(maxsize=320)
            self.active = True
            self._thread = threading.Thread(target=self._writer_loop, args=(sdir,), daemon=True, name="UavDatasetWriter")
            self._thread.start()
        return self.status_dict("recording")

    def stop(self):
        with self._lock:
            already_idle = not self.active and self._thread is None
            if not already_idle:
                self.active = False
                th = self._thread
                self._thread = None
                self._stop_evt.set()
            else:
                th = None
        if already_idle:
            return self.status_dict("idle")
        if th is not None:
            th.join(timeout=8.0)
        return self.status_dict("stopped")

    def _enqueue(self, item):
        q = self._queue
        if not self.active or q is None:
            return
        try:
            q.put_nowait(item)
        except queue.Full:
            with self._lock:
                self.dropped_items += 1

    def record_imu(self, stamp_ns_val: int, recv_mono_ns: int, gyro_xyz, acc_xyz):
        if not self.active:
            return
        self._enqueue(("imu", (int(stamp_ns_val), int(recv_mono_ns), gyro_xyz, acc_xyz)))

    def record_odometry(self, stamp_ns_val: int, reset_id: int, pos_xyz, quat_xyzw, vel_xyz):
        if not self.active:
            return
        self._enqueue(("odom", (int(stamp_ns_val), int(reset_id), pos_xyz, quat_xyzw, vel_xyz)))

    def wants_rgb_now(self, recv_mono: float) -> bool:
        return bool(self.active and self.save_images and (recv_mono - self._last_image_mono >= self.image_interval_s))

    def record_rgb(self, bgr_img: np.ndarray, stamp_s: float, recv_mono: float, boxes_2d, infer_ms: float):
        if not self.wants_rgb_now(recv_mono):
            return
        self._last_image_mono = recv_mono
        self._enqueue(
            (
                "rgb",
                (
                    bgr_img.copy(),
                    int(round(stamp_s * 1e9)),
                    int(round(recv_mono * 1e9)),
                    [list(b) for b in boxes_2d],
                    round(float(infer_ms), 2),
                ),
            )
        )

    def record_lidar_scan(
        self,
        raw_points_5d: np.ndarray,
        deskewed_ground_xyzi: np.ndarray,
        raw_end_ns: int,
        point_stamp_ns: int,
        pose_dict: dict,
        odom_meta: dict,
        online_det: dict,
        raw_base_ns: int = 0,
    ):
        if not self.active:
            return
        raw_copy = np.array(raw_points_5d, dtype=np.float32, copy=True)
        desk_copy = (
            np.array(deskewed_ground_xyzi, dtype=np.float32, copy=True)
            if deskewed_ground_xyzi is not None
            else None
        )
        self._enqueue(
            (
                "scan",
                (
                    raw_copy,
                    desk_copy,
                    int(raw_base_ns),
                    int(raw_end_ns),
                    int(point_stamp_ns),
                    time.time_ns(),
                    time.monotonic_ns(),
                    pose_dict,
                    odom_meta,
                    online_det,
                ),
            )
        )

    def _writer_loop(self, sdir: Path):
        try:
            os.nice(10)
        except Exception:
            pass
        imu_fp = (sdir / "imu.csv").open("w", encoding="utf-8", buffering=65536)
        odom_fp = (sdir / "odometry.csv").open("w", encoding="utf-8", buffering=32768)
        frames_fp = (sdir / "frames.jsonl").open("w", encoding="utf-8", buffering=1)
        rgb_fp = (sdir / "rgb_frames.jsonl").open("w", encoding="utf-8", buffering=1)
        imu_fp.write("stamp_ns,recv_mono_ns,gx,gy,gz,ax,ay,az\n")
        odom_fp.write("stamp_ns,reset_id,px,py,pz,qx,qy,qz,qw,vx,vy,vz\n")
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
                            self.last_error = "磁盘空间不足 15 GiB，已自动保护停止"
                            self.active = False
                        break

                if kind == "imu":
                    st_ns, mono_ns, g, a = payload
                    line = f"{st_ns},{mono_ns},{g[0]:.7f},{g[1]:.7f},{g[2]:.7f},{a[0]:.6f},{a[1]:.6f},{a[2]:.6f}\n"
                    imu_fp.write(line)
                    with self._lock:
                        self.imu_written += 1
                        self.bytes_written += len(line)
                elif kind == "odom":
                    st_ns, rid, p, qt, v = payload
                    line = (
                        f"{st_ns},{rid},{p[0]:.6f},{p[1]:.6f},{p[2]:.6f},"
                        f"{qt[0]:.7f},{qt[1]:.7f},{qt[2]:.7f},{qt[3]:.7f},"
                        f"{v[0]:.5f},{v[1]:.5f},{v[2]:.5f}\n"
                    )
                    odom_fp.write(line)
                    with self._lock:
                        self.odom_written += 1
                        self.bytes_written += len(line)
                elif kind == "rgb":
                    bgr, st_ns, mono_ns, boxes_2d, inf_ms = payload
                    ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 82])
                    if ok:
                        rel_img = f"images/{img_idx:06d}.jpg"
                        jpg_bytes = jpg.tobytes()
                        (sdir / rel_img).write_bytes(jpg_bytes)
                        rec_line = (
                            json.dumps(
                                {
                                    "image_idx": img_idx,
                                    "stamp_ns": st_ns,
                                    "uav_mono_ns": mono_ns,
                                    "file": rel_img,
                                    "yolo_boxes_2d": boxes_2d,
                                    "yolo_infer_ms": inf_ms,
                                },
                                separators=(",", ":"),
                                ensure_ascii=False,
                            )
                            + "\n"
                        )
                        rgb_fp.write(rec_line)
                        img_idx += 1
                        with self._lock:
                            self.images_written += 1
                            self.bytes_written += len(jpg_bytes) + len(rec_line)
                elif kind == "scan":
                    (
                        raw_5d,
                        desk_4d,
                        raw_base_ns,
                        raw_end_ns,
                        pt_stamp_ns,
                        wall_ns,
                        mono_ns,
                        pose_dict,
                        odom_meta,
                        online_det,
                    ) = payload
                    raw_rel = f"raw_clouds/{frame_idx:06d}.tbin.lz4"
                    raw_blob = pack_tbin_lz4(raw_5d)
                    (sdir / raw_rel).write_bytes(raw_blob)
                    added_bytes = len(raw_blob)

                    desk_rel = None
                    if desk_4d is not None and len(desk_4d) > 0:
                        desk_rel = f"deskewed_clouds/{frame_idx:06d}.tbin.lz4"
                        desk_blob = pack_tbin_lz4(desk_4d)
                        (sdir / desk_rel).write_bytes(desk_blob)
                        added_bytes += len(desk_blob)

                    meta_rec = {
                        "frame_idx": frame_idx,
                        "raw_base_ns": raw_base_ns,
                        "raw_end_ns": raw_end_ns,
                        "point_stamp_ns": pt_stamp_ns,
                        "uav_wall_ns": wall_ns,
                        "uav_mono_ns": mono_ns,
                        "raw_cloud_file": raw_rel,
                        "raw_points_count": int(len(raw_5d)),
                        "deskewed_cloud_file": desk_rel,
                        "deskewed_points_count": int(len(desk_4d)) if desk_4d is not None else 0,
                        "attitude_pose": pose_dict,
                        "fastlio_odom": odom_meta,
                        "online_detections": online_det,
                    }
                    f_line = (
                        json.dumps(
                            meta_rec,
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
                        self.bytes_written += added_bytes + len(f_line)
        except Exception as exc:
            with self._lock:
                self.last_error = str(exc)[:240]
                self.active = False
        finally:
            for fp in (imu_fp, odom_fp, frames_fp, rgb_fp):
                try:
                    fp.flush()
                    fp.close()
                except Exception:
                    pass
            manifest = {
                "schema_version": 1,
                "platform": "AMOV_P450",
                "session_id": self.session_id,
                "start_wall_ns": self.start_wall_ns,
                "start_mono_ns": self.start_mono_ns,
                "stop_wall_ns": time.time_ns(),
                "stop_mono_ns": time.monotonic_ns(),
                "frames_written": self.frames_written,
                "imu_written": self.imu_written,
                "odom_written": self.odom_written,
                "images_written": self.images_written,
                "bytes_written": self.bytes_written,
                "dropped_items": self.dropped_items,
                "cloud_encoding": "AGPC_transposed_float32_lz4",
                "raw_cloud_columns": ["x", "y", "z", "reflectivity", "offset_time_s"],
                "deskewed_cloud_columns": ["x", "y", "z", "intensity"],
                "error": self.last_error,
            }
            try:
                (sdir / "manifest.json").write_text(
                    json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8"
                )
            except Exception:
                pass
