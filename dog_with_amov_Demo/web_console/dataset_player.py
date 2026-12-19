"""Synchronized 3D LiDAR + Pose + Kinematics + RGB local dataset replay engine (Python 3.8+)."""

import json
import math
from pathlib import Path
import time
import numpy as np

from dog_perception.dataset_recorder import unpack_tbin_lz4
from dog_perception.wire_stream import validate_control


def _quat_to_rot(quat_xyzw) -> np.ndarray:
    x, y, z, w = [float(v) for v in quat_xyzw]
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9 or not math.isfinite(n):
        return np.eye(3, dtype=np.float64)
    x, y, z, w = x / n, y / n, z / n, w / n
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=np.float64,
    )


def _pose_matrix(xyz, quat_xyzw) -> np.ndarray:
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = _quat_to_rot(quat_xyzw)
    mat[:3, 3] = [float(xyz[0]), float(xyz[1]), float(xyz[2])]
    return mat


def _rigid_inv(mat: np.ndarray) -> np.ndarray:
    r_t = mat[:3, :3].T
    out = np.eye(4, dtype=np.float64)
    out[:3, :3] = r_t
    out[:3, 3] = -(r_t @ mat[:3, 3])
    return out


def _transform_xyz(mat: np.ndarray, pts: np.ndarray) -> np.ndarray:
    if pts is None or len(pts) == 0:
        return np.empty((0, 3), dtype=np.float32)
    rot = mat[:3, :3].astype(np.float32)
    trans = mat[:3, 3].astype(np.float32)
    return np.ascontiguousarray(pts[:, :3] @ rot.T + trans, dtype=np.float32)


def is_session_dir(path: Path) -> bool:
    p = Path(path)
    return p.is_dir() and ((p / "dog_x30" / "frames.jsonl").is_file() or (p / "uav_p450" / "frames.jsonl").is_file())


def discover_local_sessions(roots) -> list:
    """Discover pulled dataset sessions under candidate root directories (up to 2 levels deep)."""
    found = {}
    for raw in roots:
        if not raw:
            continue
        base = Path(raw).expanduser()
        if not base.exists():
            continue
        base = base.resolve()
        candidates = [base]
        if not is_session_dir(base) and base.is_dir():
            try:
                for child in base.iterdir():
                    if child.is_dir() and not child.name.startswith("."):
                        candidates.append(child)
                        if not is_session_dir(child):
                            for grand in child.iterdir():
                                if grand.is_dir() and not grand.name.startswith("."):
                                    candidates.append(grand)
            except OSError:
                pass
        for cand in candidates:
            if not is_session_dir(cand):
                continue
            key = str(cand.resolve())
            if key in found:
                continue
            dog_mf = cand / "dog_x30" / "manifest.json"
            uav_mf = cand / "uav_p450" / "manifest.json"
            d_frames = 0
            u_frames = 0
            dur_s = 0.0
            if dog_mf.is_file():
                try:
                    dm = json.loads(dog_mf.read_text(encoding="utf-8"))
                    d_frames = int(dm.get("frames_written", 0))
                    t0, t1 = int(dm.get("start_mono_ns", 0)), int(dm.get("stop_mono_ns", 0))
                    if t1 > t0 > 0:
                        dur_s = round((t1 - t0) * 1e-9, 1)
                except Exception:
                    pass
            if uav_mf.is_file():
                try:
                    um = json.loads(uav_mf.read_text(encoding="utf-8"))
                    u_frames = int(um.get("frames_written", 0))
                    if dur_s <= 0:
                        t0, t1 = int(um.get("start_mono_ns", 0)), int(um.get("stop_mono_ns", 0))
                        if t1 > t0 > 0:
                            dur_s = round((t1 - t0) * 1e-9, 1)
                except Exception:
                    pass
            has_rgb = (cand / "uav_p450" / "rgb_frames.jsonl").is_file()
            found[key] = {
                "session_id": cand.name,
                "path": key,
                "dog_frames": d_frames,
                "uav_frames": u_frames,
                "duration_s": dur_s,
                "has_rgb": has_rgb,
            }
    return sorted(found.values(), key=lambda item: item["session_id"], reverse=True)


class DatasetPlayer:
    """Interactive time-synchronized 3D player for pulled X30 + AMOV P450 sessions."""

    def __init__(self, session_dir):
        self.session_dir = Path(session_dir).expanduser().resolve()
        if not is_session_dir(self.session_dir):
            raise FileNotFoundError("未找到有效的双端采集会话目录: %s" % self.session_dir)
        self.session_id = self.session_dir.name
        self.dog_dir = self.session_dir / "dog_x30"
        self.uav_dir = self.session_dir / "uav_p450"

        self.dog_frames = self._load_jsonl(self.dog_dir / "frames.jsonl")
        self.uav_frames = self._load_jsonl(self.uav_dir / "frames.jsonl")
        self.rgb_frames = self._load_jsonl(self.uav_dir / "rgb_frames.jsonl")
        if not self.dog_frames:
            raise ValueError("会话缺少 dog_x30/frames.jsonl 帧记录")

        self.total_frames = len(self.dog_frames)
        self.t0_dog_mono_ns = int(self.dog_frames[0].get("dog_mono_ns", 0))
        self.dog_times_s = [
            max(0.0, (int(f.get("dog_mono_ns", self.t0_dog_mono_ns)) - self.t0_dog_mono_ns) * 1e-9)
            for f in self.dog_frames
        ]
        self.duration_s = self.dog_times_s[-1] if self.dog_times_s else 0.0

        # Bidirectional clock mapping: dog_mono_ns -> uav_wall_ns
        self._uav_offset_ns = self._compute_clock_offset()

        self._uav_stamps_ns = np.array(
            [
                int(f.get("point_stamp_ns") or f.get("raw_end_ns") or f.get("uav_wall_ns") or 0)
                for f in self.uav_frames
            ],
            dtype=np.int64,
        )
        self._rgb_stamps_ns = np.array(
            [int(r.get("stamp_ns") or 0) for r in self.rgb_frames],
            dtype=np.int64,
        )
        self._js_mono_ns, self._js_samples = self._load_joint_states(self.dog_dir / "kinematics.jsonl")
        self._dog_trails, self._dog_dists, self._uav_trails, self._uav_dists = self._precompute_trails()

        # Playback & viewport state
        first_det = self.dog_frames[0].get("online_dog_detection") or {}
        raw_model = str(first_det.get("model") or "pointpillars:320")
        dog_model = "centerpoint" if "centerpoint" in raw_model else "pointpillars"
        dog_grid = "256" if "256" in raw_model else "320"
        uav_det0 = (self.uav_frames[0].get("online_detections") or {}) if self.uav_frames else {}

        self.cfg = dict(
            dog_detect_enabled=bool(first_det.get("enabled", True)),
            dog_model=dog_model,
            dog_grid=dog_grid,
            dog_conf=float(first_det.get("conf_thresh", 0.30)),
            dog_detect_hz=6.0,
            record_enabled=False,
            uav_link_enabled=bool(self.uav_frames),
            uav_detect_enabled=bool(uav_det0.get("enabled", True)),
            uav_lidar_model=str(uav_det0.get("lidar_backend") or "centerpoint"),
            uav_conf=float(uav_det0.get("lidar_conf", 0.28)),
            dog_max_points=24000,
            uav_max_points=14000,
            stream_hz=10.0,
            anchor_frozen=False,
            shared_map_enabled=False,
        )

        self.playing = True
        self.loop = True
        self.speed = 1.0
        self.cursor_idx = 0
        self._play_anchor_mono = time.monotonic()
        self._play_anchor_t_s = 0.0
        self.seq = 0

    @staticmethod
    def _load_jsonl(path: Path) -> list:
        if not path.is_file():
            return []
        rows = []
        with path.open("r", encoding="utf-8", errors="replace") as fp:
            for line in fp:
                line = line.strip()
                if line:
                    try:
                        rows.append(json.loads(line))
                    except Exception:
                        continue
        return rows

    def _compute_clock_offset(self) -> int:
        clk_path = self.dog_dir / "clock_sync.jsonl"
        best_rtt = 1e9
        best_offset = None
        sync_gate_offset = None
        for row in self._load_jsonl(clk_path):
            ev = row.get("event")
            if ev == "pong":
                d_m = int(row.get("dog_mono_ns") or 0)
                u_w = int(row.get("uav_wall_ns") or 0)
                rtt = float(row.get("rtt_ms") if row.get("rtt_ms") is not None else 999.0)
                if d_m > 0 and u_w > 0 and rtt < best_rtt:
                    best_rtt = rtt
                    best_offset = u_w - d_m
            elif ev == "sync_gate_opened":
                d_m = int(row.get("dog_mono_ns") or 0)
                u_w = int(row.get("uav_start_wall_ns") or 0)
                if d_m > 0 and u_w > 0:
                    sync_gate_offset = u_w - d_m
        if best_offset is not None:
            return best_offset
        if sync_gate_offset is not None:
            return sync_gate_offset
        if self.uav_frames:
            u0 = int(
                self.uav_frames[0].get("point_stamp_ns")
                or self.uav_frames[0].get("raw_end_ns")
                or self.uav_frames[0].get("uav_wall_ns")
                or 0
            )
            return u0 - self.t0_dog_mono_ns
        return 0

    @staticmethod
    def _load_joint_states(path: Path):
        if not path.is_file():
            return np.empty(0, dtype=np.int64), []
        stamps = []
        samples = []
        with path.open("r", encoding="utf-8", errors="replace") as fp:
            for line in fp:
                if '"joint_states"' not in line:
                    continue
                try:
                    row = json.loads(line)
                except Exception:
                    continue
                if row.get("type") != "joint_states":
                    continue
                stamps.append(int(row.get("dog_mono_ns") or 0))
                samples.append([row.get("name") or [], row.get("pos") or []])
        return np.array(stamps, dtype=np.int64), samples

    def _precompute_trails(self):
        dog_pts = []
        uav_pts = []
        dog_trails = []
        uav_trails = []
        dog_dists = []
        uav_dists = []
        d_acc = 0.0
        u_acc = 0.0
        for f in self.dog_frames:
            dw = f.get("T_world_from_base") or {}
            d_xyz = dw.get("xyz")
            if d_xyz and len(d_xyz) == 3:
                pt = [round(float(v), 3) for v in d_xyz]
                if not dog_pts:
                    dog_pts.append(pt)
                else:
                    step = math.dist(dog_pts[-1], pt)
                    if step >= 0.03:
                        if step <= 5.0:
                            d_acc += step
                        dog_pts.append(pt)
            reg = f.get("online_air_ground_registration") or {}
            uw = reg.get("uav_pose_world")
            u_xyz = uw.get("xyz") if isinstance(uw, dict) else None
            if u_xyz and len(u_xyz) == 3:
                upt = [round(float(v), 3) for v in u_xyz]
                if not uav_pts:
                    uav_pts.append(upt)
                else:
                    ustep = math.dist(uav_pts[-1], upt)
                    if ustep >= 0.03:
                        if ustep <= 5.0:
                            u_acc += ustep
                        uav_pts.append(upt)
            dog_trails.append(dog_pts[-240:])
            uav_trails.append(uav_pts[-180:])
            dog_dists.append(round(d_acc, 2))
            uav_dists.append(round(u_acc, 2))
        return dog_trails, dog_dists, uav_trails, uav_dists

    @staticmethod
    def _nearest_index(arr: np.ndarray, target_ns: int, max_delta_ns: int):
        if len(arr) == 0:
            return None
        pos = int(np.searchsorted(arr, target_ns))
        best_idx = None
        best_err = max_delta_ns + 1
        for cand in (pos - 1, pos):
            if 0 <= cand < len(arr):
                err = abs(int(arr[cand]) - target_ns)
                if err < best_err:
                    best_err = err
                    best_idx = cand
        return best_idx if best_err <= max_delta_ns else None

    def _read_dog_cloud_local(self, frame_rec: dict) -> np.ndarray:
        idx = int(frame_rec.get("frame_idx", 0))
        bin_path = self.dog_dir / "clouds_xyzi_bin" / ("%06d.bin" % idx)
        if bin_path.is_file():
            raw = np.fromfile(str(bin_path), dtype="<f4")
            return raw.reshape(-1, 4) if len(raw) >= 4 else np.empty((0, 4), dtype=np.float32)
        rel = frame_rec.get("cloud_file") or ("clouds/%06d.tbin.lz4" % idx)
        tbin_path = self.dog_dir / rel
        if tbin_path.is_file():
            return unpack_tbin_lz4(tbin_path.read_bytes())[:, :4]
        return np.empty((0, 4), dtype=np.float32)

    def _read_uav_cloud_ground(self, uav_rec: dict) -> np.ndarray:
        idx = int(uav_rec.get("frame_idx", 0))
        desk_bin = self.uav_dir / "deskewed_clouds_xyzi_bin" / ("%06d.bin" % idx)
        if desk_bin.is_file():
            raw = np.fromfile(str(desk_bin), dtype="<f4")
            if len(raw) >= 4:
                return raw.reshape(-1, 4)
        desk_rel = uav_rec.get("deskewed_cloud_file")
        if desk_rel:
            desk_tbin = self.uav_dir / desk_rel
            if desk_tbin.is_file():
                return unpack_tbin_lz4(desk_tbin.read_bytes())[:, :4]
        # Fallback: level raw scan via attitude_pose
        raw_bin = self.uav_dir / "raw_clouds_xyzit_bin" / ("%06d.bin" % idx)
        pts = None
        if raw_bin.is_file():
            arr = np.fromfile(str(raw_bin), dtype="<f4")
            if len(arr) >= 5:
                pts = arr.reshape(-1, 5)[:, :4].copy()
        if pts is None:
            raw_rel = uav_rec.get("raw_cloud_file")
            if raw_rel and (self.uav_dir / raw_rel).is_file():
                pts = unpack_tbin_lz4((self.uav_dir / raw_rel).read_bytes())[:, :4].copy()
        if pts is None or len(pts) == 0:
            return np.empty((0, 4), dtype=np.float32)
        pose = uav_rec.get("attitude_pose") or {}
        lvl = pose.get("level_from_lidar")
        if lvl is not None:
            r_lvl = np.asarray(lvl, dtype=np.float32)
            if r_lvl.shape == (3, 3):
                pts[:, :3] = pts[:, :3] @ r_lvl.T
        pts[:, 2] += float(pose.get("uav_height_m") or 0.0)
        return pts

    @staticmethod
    def _subsample_xyz(pts_xyz: np.ndarray, max_pts: int) -> np.ndarray:
        if max_pts <= 0 or len(pts_xyz) == 0:
            return np.empty((0, 3), dtype=np.float32)
        valid = np.isfinite(pts_xyz).all(axis=1)
        pts = pts_xyz[valid]
        if len(pts) > max_pts:
            step = max(1, len(pts) // max_pts)
            pts = pts[::step][:max_pts]
        return np.ascontiguousarray(pts, dtype=np.float32)

    def get_rgb_jpeg(self, image_idx: int):
        if not (0 <= image_idx < len(self.rgb_frames)):
            return None
        rel = str(self.rgb_frames[image_idx].get("file") or "")
        if not rel or ".." in rel or rel.startswith("/"):
            return None
        target = (self.uav_dir / rel).resolve()
        uav_root = self.uav_dir.resolve()
        if uav_root in target.parents and target.is_file():
            return target.read_bytes()
        return None

    def set_cursor(self, idx: int):
        self.cursor_idx = max(0, min(self.total_frames - 1, int(idx)))
        self._play_anchor_t_s = self.dog_times_s[self.cursor_idx]
        self._play_anchor_mono = time.monotonic()

    def apply_replay_control(self, obj: dict):
        if "play" in obj:
            want_play = bool(obj["play"])
            if want_play and not self.playing:
                if self.cursor_idx >= self.total_frames - 1:
                    self.cursor_idx = 0
                self._play_anchor_t_s = self.dog_times_s[self.cursor_idx]
                self._play_anchor_mono = time.monotonic()
            elif not want_play and self.playing:
                self._play_anchor_t_s = self.dog_times_s[self.cursor_idx]
            self.playing = want_play
        if "speed" in obj:
            spd = float(obj["speed"])
            if math.isfinite(spd) and 0.1 <= spd <= 8.0:
                self._play_anchor_t_s = self.dog_times_s[self.cursor_idx]
                self._play_anchor_mono = time.monotonic()
                self.speed = spd
        if "loop" in obj:
            self.loop = bool(obj["loop"])
        if "seek" in obj:
            self.set_cursor(int(obj["seek"]))
        if "step" in obj:
            self.playing = False
            self.set_cursor(self.cursor_idx + int(obj["step"]))

    def control(self, obj: dict):
        if obj.get("cmd") == "replay_control":
            self.apply_replay_control(obj)
            return
        o = validate_control(obj)
        cmd = o.pop("cmd")
        if cmd == "set_stream_budget":
            self.cfg.update(o)
        elif cmd == "set_dog_config":
            if "enabled" in o:
                self.cfg["dog_detect_enabled"] = o["enabled"]
            if "conf" in o:
                self.cfg["dog_conf"] = o["conf"]
        elif cmd == "set_uav_config":
            if "link_enabled" in o:
                self.cfg["uav_link_enabled"] = o["link_enabled"]
            if "enabled" in o:
                self.cfg["uav_detect_enabled"] = o["enabled"]
            if "lidar_conf" in o:
                self.cfg["uav_conf"] = o["lidar_conf"]

    def _advance_clock(self):
        if not self.playing:
            return self.cursor_idx
        now = time.monotonic()
        target_t = self._play_anchor_t_s + (now - self._play_anchor_mono) * self.speed
        if target_t >= self.duration_s:
            if self.loop and self.total_frames > 1:
                target_t = target_t % max(0.05, self.duration_s)
                self._play_anchor_t_s = target_t
                self._play_anchor_mono = now
            else:
                self.cursor_idx = self.total_frames - 1
                self.playing = False
                return self.cursor_idx
        # Binary search in dog_times_s
        lo, hi = 0, self.total_frames - 1
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if self.dog_times_s[mid] <= target_t:
                lo = mid
            else:
                hi = mid - 1
        self.cursor_idx = lo
        return self.cursor_idx

    def frame(self):
        self.seq += 1
        idx = self._advance_clock()
        df = self.dog_frames[idx]
        dog_mono_ns = int(df.get("dog_mono_ns", self.t0_dog_mono_ns))
        est_uav_ns = dog_mono_ns + self._uav_offset_ns

        # 1. Transform X30 dog cloud into unified world frame
        tw_b_info = df.get("T_world_from_base") or {"xyz": [0.0, 0.0, 0.0], "quat_xyzw": [0.0, 0.0, 0.0, 1.0]}
        T_world_base = _pose_matrix(tw_b_info["xyz"], tw_b_info["quat_xyzw"])
        tm_b_mat = (df.get("T_map_from_base") or {}).get("matrix_4x4")
        tm_l_mat = df.get("T_map_from_lidar")
        if tm_b_mat is not None and tm_l_mat is not None:
            T_map_base = np.asarray(tm_b_mat, dtype=np.float64)
            T_map_lidar = np.asarray(tm_l_mat, dtype=np.float64)
            T_world_lidar = T_world_base @ _rigid_inv(T_map_base) @ T_map_lidar
        else:
            T_world_lidar = T_world_base
        dog_local = self._read_dog_cloud_local(df)
        dog_world = self._subsample_xyz(_transform_xyz(T_world_lidar, dog_local), int(self.cfg["dog_max_points"]))

        # 2. Pair and transform AMOV P450 cloud into unified world frame
        reg = df.get("online_air_ground_registration") or {}
        T_w_ug_list = reg.get("T_world_from_uav_ground")
        uav_idx = self._nearest_index(self._uav_stamps_ns, est_uav_ns, max_delta_ns=600_000_000)
        uf = self.uav_frames[uav_idx] if uav_idx is not None else None
        uav_world = np.empty((0, 3), dtype=np.float32)
        uav_in_pts = 0
        if self.cfg["uav_link_enabled"] and uf is not None and T_w_ug_list is not None:
            uav_ground = self._read_uav_cloud_ground(uf)
            uav_in_pts = len(uav_ground)
            T_w_ug = np.asarray(T_w_ug_list, dtype=np.float64)
            uav_world = self._subsample_xyz(_transform_xyz(T_w_ug, uav_ground), int(self.cfg["uav_max_points"]))

        # 3. Pair 12-DOF X30 leg joint states & 5 Hz D435i RGB image
        js_idx = self._nearest_index(self._js_mono_ns, dog_mono_ns, max_delta_ns=300_000_000)
        dog_js = self._js_samples[js_idx] if js_idx is not None else [[], []]

        rgb_idx = self._nearest_index(self._rgb_stamps_ns, est_uav_ns, max_delta_ns=600_000_000)
        rgb_rec = self.rgb_frames[rgb_idx] if rgb_idx is not None else None

        # 4. Online detections & telemetry
        dog_det = df.get("online_dog_detection") or {}
        uav_det = (uf.get("online_detections") or {}) if uf is not None else {}
        uav_odom = (uf.get("fastlio_odom") or {}) if uf is not None else {}

        raw_targets = df.get("online_global_fused_targets") or []
        targets = []
        for t in raw_targets:
            role = t.get("role", "")
            conf = float(t.get("confidence", 0.0))
            if role == "VEHICLE_ONLY" and (not self.cfg["dog_detect_enabled"] or conf < self.cfg["dog_conf"]):
                continue
            if role == "UAV_BLIND_SPOT" and (not self.cfg["uav_detect_enabled"] or conf < self.cfg["uav_conf"]):
                continue
            if not self.cfg["dog_detect_enabled"] and not self.cfg["uav_detect_enabled"]:
                continue
            targets.append(t)

        dog_pose = dict(tw_b_info, distance_m=self._dog_dists[idx])
        uav_pose_raw = reg.get("uav_pose_world")
        uav_pose = dict(uav_pose_raw, distance_m=self._uav_dists[idx]) if isinstance(uav_pose_raw, dict) else None

        tele = dict(
            cpu_temp_c=None,
            cpu_load=None,
            dog_lidar_hz=10.0,
            pose_valid=bool(df.get("pose_valid", True)),
            battery_level=None,
            battery_voltage=None,
            uav_tcp_reachable=bool(uf is not None),
            uav_reconnect_count=0,
            uav_lidar_state="replay" if uf is not None else "offline",
            uav_lidar_backend=uav_det.get("lidar_backend", self.cfg["uav_lidar_model"]),
            uav_lidar_fps=10.0 if uf is not None else 0.0,
            uav_infer_ms=uav_det.get("lidar_infer_ms"),
            uav_rgb_state="replay" if rgb_rec is not None else "none",
            uav_odom_valid=bool(uav_odom.get("valid", uf is not None)),
            uav_odom_degenerated=bool(uav_odom.get("degenerated", False)),
            uav_clock_synced=True,
            uav_last_frame_age_s=0.0,
            uav_input_points=uav_in_pts,
            uav_rtt_ms=1.8,
        )

        rgb_meta = None
        if rgb_rec is not None:
            im_idx = int(rgb_rec.get("image_idx", rgb_idx))
            rgb_meta = {
                "image_idx": im_idx,
                "url": "/api/replay_image?sid=%s&idx=%d" % (self.session_id, im_idx),
                "yolo_boxes_2d": rgb_rec.get("yolo_boxes_2d") or [],
                "yolo_infer_ms": rgb_rec.get("yolo_infer_ms", 0.0),
            }

        meta = dict(
            mode="joint_air_ground",
            seq=self.seq,
            active_config=self.cfg.copy(),
            dog_model_state="replay",
            telemetry=tele,
            dog_pose_world=dog_pose,
            dog_joint_states=dog_js,
            dog_trail=self._dog_trails[idx],
            uav_pose_world=uav_pose if self.cfg["uav_link_enabled"] else None,
            uav_trail=self._uav_trails[idx] if self.cfg["uav_link_enabled"] else [],
            fused_targets=targets,
            uav_state="connected" if (self.cfg["uav_link_enabled"] and uf is not None) else "paused",
            uav_rtt_ms=1.8,
            uav_infer_ms=uav_det.get("lidar_infer_ms"),
            dog_infer_ms=dog_det.get("infer_ms"),
            registration_state=reg.get("registration_state", "LOCKED"),
            alignment=reg.get("alignment"),
            shared_map_voxels=dict(dog=len(dog_local), uav=uav_in_pts),
            uav_submap_frames=16,
            sim_recorded_frames=0,
            dataset_recorder=dict(
                state="idle",
                active=False,
                session_id=self.session_id,
                save_images=True,
                handshake_ms=0.0,
                error="",
                dog=dict(state="idle", frames=self.total_frames, bytes=0, free_gb=None, error=""),
                uav=dict(state="idle", frames=len(self.uav_frames), bytes=0, free_gb=None, error=""),
            ),
            replay=dict(
                session_id=self.session_id,
                session_dir=str(self.session_dir),
                playing=self.playing,
                loop=self.loop,
                speed=self.speed,
                frame_idx=idx,
                total_frames=self.total_frames,
                elapsed_s=round(self.dog_times_s[idx], 2),
                duration_s=round(self.duration_s, 2),
                rgb=rgb_meta,
            ),
        )
        return dog_world, uav_world, meta
