#!/usr/bin/env python3
"""Onboard Air-Ground Joint Perception Master Node running on JueYing X30 (.106).

X30 (.106) acts as the MAIN joint perception computer:
  1. Ingests X30's live 360-deg LiDAR (/lidar_points) + SLAM TF (map -> base_link -> lidar_link)
     and runs onboard OpenVINO INT8 PointPillars / CenterPoint 3D pedestrian detection.
  2. Connects directly over X30's 5GHz Wi-Fi hotspot (X30021369_5G) to AMOV P450 (192.168.1.50),
     pulling AMOV's live FAST-LIO deskewed registration_cloud + onboard TensorRT 3D pedestrian tracks
     via P45E v2.1.
  3. Runs Gravity-Constrained BBS3D + Point-to-Plane ICP global registration (RegistrationEngine)
     and cross-platform target fusion (GlobalAirGroundObjectFuser) directly onboard X30 (.106).
  4. Streams synchronized unified-frame (dog_cloud, aligned_amov_cloud, fused_targets, status)
     with credit-based flow control for zero-lag RViz2 visualization.
"""

import argparse
from collections import deque
from datetime import datetime
import json
import math
import os
from pathlib import Path
import queue
import signal
import socket
import sys
import threading
import time

# Force single-thread BLAS/OMP before importing numpy/scipy/openvino to protect X30 localization_rosnode
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

SCRIPT_DIR = Path(__file__).resolve().parent
SITE_PKGS = SCRIPT_DIR / "site-packages"
if SITE_PKGS.is_dir() and str(SITE_PKGS) not in sys.path:
    sys.path.insert(0, str(SITE_PKGS))
if "/opt/ros/noetic/lib/python3/dist-packages" not in sys.path:
    sys.path.insert(1 if SITE_PKGS.is_dir() else 0, "/opt/ros/noetic/lib/python3/dist-packages")
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import numpy as np
from scipy.spatial.transform import Rotation
import rospy
import tf2_ros
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, PointCloud2
try:
    from std_msgs.msg import Float64MultiArray, Int32
    from tf2_msgs.msg import TFMessage
except ImportError:
    Float64MultiArray = Int32 = TFMessage = object

from air_ground_core.object_fusion import (
    CO_OBSERVED,
    GlobalAirGroundObjectFuser,
    Observation,
    UAV_BLIND_SPOT,
    VEHICLE_ONLY,
    format_target_badge,
    transformed_box,
    uav_observations,
)
from air_ground_core.registration import (
    RegistrationEngine,
    VehicleStaticReference,
    rigid,
    static_mask,
    transform_points,
    yaw_transform,
)
from air_ground_core.uav_client import STATUS as UAV_CH_STATUS, SshOptions, UavSnapshot, UavStreamClient
try:
    from dataset_recorder import DogDatasetRecorder, ros_image_to_cv2
except ImportError:
    from dog_perception.dataset_recorder import DogDatasetRecorder, ros_image_to_cv2
from onboard_detector import (
    DogGroundNormalizer,
    OpenVinoCenterPointDetector,
    OpenVinoPointPillarsDetector,
    PedestrianTracker3D,
    count_points_in_boxes,
)
from wire_stream import pack_joint_frame, pack_status, validate_control
from x30_cloud_sender import extract_xyzi_and_end_ns, extract_xyzit_and_end_ns


def pose_to_matrix(xyz, quat_xyzw) -> np.ndarray:
    q = np.asarray(quat_xyzw, dtype=np.float64)
    qn = float(np.linalg.norm(q))
    if qn < 1e-8 or not np.isfinite(qn):
        rot = np.eye(3)
    else:
        rot = Rotation.from_quat(q / qn).as_matrix()
    return rigid(rot, xyz)


def matrix_to_xyz_quat(mat: np.ndarray):
    rot = Rotation.from_matrix(mat[:3, :3])
    xyz = [float(v) for v in mat[:3, 3]]
    quat = [float(v) for v in rot.as_quat()]
    yaw_d, pitch_d, roll_d = [float(v) for v in rot.as_euler("ZYX", degrees=True)]
    rpy_deg = [round(roll_d, 2), round(pitch_d, 2), round(yaw_d, 2)]
    return xyz, quat, rpy_deg


class JointSessionRecorder:
    """Records joint air-ground fused pedestrian targets locally on X30 SSD."""

    def __init__(self, base_dir: Path, dog_model: str, uav_host: str):
        ts = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.session_id = f"joint_{ts}_{os.getpid() % 10000:04d}"
        self.session_dir = Path(base_dir) / "joint_sessions" / self.session_id
        self.session_dir.mkdir(parents=True, exist_ok=True)
        manifest = {
            "schema_version": 1,
            "session_id": self.session_id,
            "created_at": datetime.now().isoformat(),
            "master_host": "x30-perception (192.168.1.106)",
            "uav_host": uav_host,
            "dog_model": dog_model,
            "unified_frame": "map",
        }
        (self.session_dir / "manifest.json").write_text(
            json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8"
        )
        self._fp = (self.session_dir / "joint_targets.jsonl").open("w", encoding="utf-8", buffering=1)
        self._lock = threading.Lock()

    def write(self, record: dict):
        line = json.dumps(record, separators=(",", ":"), ensure_ascii=False, allow_nan=False)
        with self._lock:
            if not self._fp.closed:
                self._fp.write(line + "\n")

    def close(self):
        with self._lock:
            try:
                self._fp.close()
            except Exception:
                pass


class SharedExplorationMap:
    """Lightweight 64-bit spatial-hashed cumulative map for separated air-ground map sharing."""

    _BIAS = 1 << 20

    def __init__(self, resolution=0.28, dog_capacity=36000, uav_capacity=28000):
        self.resolution = float(resolution)
        self.capacities = {"dog": int(dog_capacity), "uav": int(uav_capacity)}
        self._lock = threading.Lock()
        self.clear()

    def clear(self):
        with self._lock:
            self._keys = {"dog": np.empty(0, dtype=np.int64), "uav": np.empty(0, dtype=np.int64)}
            self._pts = {
                "dog": np.empty((0, 4), dtype=np.float32),
                "uav": np.empty((0, 4), dtype=np.float32),
            }
            self._seen = {"dog": np.empty(0, dtype=np.float64), "uav": np.empty(0, dtype=np.float64)}
            self._last_ingest = {"dog": -1e9, "uav": -1e9}

    def counts(self):
        with self._lock:
            return {"dog": int(len(self._keys["dog"])), "uav": int(len(self._keys["uav"]))}

    def points(self, source):
        with self._lock:
            return self._pts[source]

    def ingest(self, source, world_pts, boxes_world, center_xyz, now_mono, radius_m=28.0, min_interval_s=0.35):
        if world_pts is None or len(world_pts) == 0:
            return
        with self._lock:
            if now_mono - self._last_ingest[source] < min_interval_s:
                return
            self._last_ingest[source] = now_mono

        pts = np.asarray(world_pts, dtype=np.float32)
        valid = np.isfinite(pts[:, :3]).all(axis=1)
        cx, cy = float(center_xyz[0]), float(center_xyz[1])
        dx = pts[:, 0] - cx
        dy = pts[:, 1] - cy
        valid &= (dx * dx + dy * dy <= radius_m * radius_m) & (pts[:, 2] >= -2.2) & (pts[:, 2] <= 24.0)
        pts = pts[valid]
        if len(pts) < 16:
            return
        if boxes_world:
            pts = pts[static_mask(pts, boxes_world, margin=0.25)]
            if len(pts) < 16:
                return
        if pts.shape[1] == 3:
            pts = np.column_stack((pts, np.zeros(len(pts), dtype=np.float32)))
        else:
            pts = pts[:, :4]

        ijk = np.floor(pts[:, :3] / self.resolution).astype(np.int64) + self._BIAS
        if np.any(ijk < 0) or np.any(ijk >= (1 << 21)):
            return
        keys = (ijk[:, 0] << 42) | (ijk[:, 1] << 21) | ijk[:, 2]
        uk, uidx = np.unique(keys, return_index=True)
        new_pts = pts[uidx]
        new_seen = np.full(len(uk), float(now_mono), dtype=np.float64)

        with self._lock:
            old_k = self._keys[source]
            if len(old_k) == 0:
                self._keys[source] = uk
                self._pts[source] = np.ascontiguousarray(new_pts, dtype=np.float32)
                self._seen[source] = new_seen
                return
            # Update existing voxels and append newly discovered voxels
            cat_k = np.concatenate((uk, old_k))
            cat_p = np.concatenate((new_pts, self._pts[source]), axis=0)
            cat_s = np.concatenate((new_seen, self._seen[source]))
            merged_k, first_idx = np.unique(cat_k, return_index=True)
            merged_p = cat_p[first_idx]
            merged_s = cat_s[first_idx]
            cap = self.capacities[source]
            if len(merged_k) > cap:
                keep = np.sort(np.argpartition(merged_s, -cap)[-cap:])
                merged_k = merged_k[keep]
                merged_p = merged_p[keep]
                merged_s = merged_s[keep]
            self._keys[source] = merged_k
            self._pts[source] = np.ascontiguousarray(merged_p, dtype=np.float32)
            self._seen[source] = merged_s


class X30JointPerceptionMaster:
    def __init__(self, binary_out, args):
        self.out = binary_out
        self.out_lock = threading.Lock()
        self.args = args
        self.running = True

        # 1. Dog onboard 3D pedestrian detector
        if args.model == "centerpoint":
            args.grid = "320"
        self.detector = None
        self._pending_detector_cfg = (args.model, args.grid, args.fp32)
        self.dog_model_label = self.label(*self._pending_detector_cfg)
        self.dog_detect_enabled = not args.dog_disabled
        self.dog_model_state = "loading" if self.dog_detect_enabled else "paused"
        self.uav_link_enabled = self.uav_detect_enabled = True
        self.commands = queue.Queue(64)
        self.dog_error = None
        self.revision = self.connects = 0
        self.health = {"uav_tcp_reachable": None, "cpu_temp_c": None, "cpu_load": None, "dog_lidar_hz": 0}
        self.battery = {}
        self.ticks = deque(maxlen=21)
        self.normalizer = DogGroundNormalizer()
        self.preview_normalizer = DogGroundNormalizer()
        self.dog_tracker = PedestrianTracker3D(assoc_gate_m=1.40, max_coast_s=0.80, min_hits=args.min_hits)

        # 2. Air-Ground registration, shared cumulative exploration map & global target fuser
        self.reference = VehicleStaticReference(frames=6, omnidirectional=True, max_radius_m=16.5)
        self.registration = RegistrationEngine(reference=self.reference, stationary=args.uav_stationary)
        self.shared_map = SharedExplorationMap()
        self.shared_map_enabled = bool(getattr(args, "shared_map", True))
        self.fuser = GlobalAirGroundObjectFuser()

        # 3. AMOV Wi-Fi P45E v2.1 client
        self.ssh_opts = SshOptions(
            host=args.uav_host,
            port=args.uav_port,
            user=args.uav_user,
            key_path=args.uav_key,
            known_hosts=args.known_hosts,
            route_check=True,
        )
        self.uav_client = None
        self._uav_config_sent = False
        self._active_uav_tier = None
        self._last_tier_switch_mono = -1e9
        self._last_uav_connect_try = -1e9
        self._last_uav_stamp_ns = None
        self._world_from_uav_ground = None
        self._last_valid_uav_cloud = None
        self._last_valid_uav_mono = -1e9
        self._dog_trail = deque(maxlen=400)
        self._dog_distance_m = 0.0
        self._uav_trail = deque(maxlen=400)
        self._uav_distance_m = 0.0
        self._latest_uav_obs = ()
        self._lock_started_mono = time.monotonic()
        self._locked_at_mono = None

        self.recorder = (
            JointSessionRecorder(Path(args.record_dir), self.dog_model_label, args.uav_host)
            if not args.no_record
            else None
        )
        self.dataset_recorder = DogDatasetRecorder(base_dir=Path(args.record_dir) / "datasets")
        self._pending_sync_session = None  # (session_id, armed_mono)
        self._calib_lock = threading.Lock()
        self._static_tfs = {}
        self._camera_left_info = None
        self._joint_ctx_lock = threading.Lock()
        self._latest_joint_ctx = {
            "T_world_from_map": np.eye(4),
            "uav_state": "disconnect",
            "registration_state": "SEARCHING",
            "alignment": None,
            "T_world_from_uav_ground": None,
            "uav_pose_world": None,
            "fused_targets": [],
        }

        # Shared slots
        self.dog_lock = threading.Lock()
        self.latest_dog_scan = (
            None  # (xyzi, scan_end_ns, header_ns, recv_mono, pose_valid, T_map_lidar, T_map_base)
        )

        self.infer_cond = threading.Condition()
        self.latest_infer_scan = None

        self.det_lock = threading.Lock()
        self.latest_dog_tracked = []
        self.latest_dog_raw_boxes_base = []  # (box7_base, score, mono_stamp)
        self.latest_dog_infer_ms = 0.0
        self.latest_floor_z = -0.11
        self.latest_floor_state = "HOLD"
        self.detect_seq = 0

        self.stream_cond = threading.Condition()
        self.latest_joint_packet = None
        self.sent_seq = 0
        self.last_acked_seq = 0
        self.last_client_rx_mono = time.monotonic()

        # ROS 1 subscribers on X30
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(5.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.odom_lock = threading.Lock()
        self.latest_odom = None
        self.odom_sub = rospy.Subscriber("/odom", Odometry, self._on_odom, queue_size=5)
        self.leg_odom_sub = rospy.Subscriber("/leg_odom", Odometry, self._on_leg_odom, queue_size=20)
        self.imu_sub = rospy.Subscriber("/imu/data", Imu, self._on_imu, queue_size=50)
        self.tf_static_sub = rospy.Subscriber("/tf_static", TFMessage, self._on_tf_static, queue_size=5)
        self.cam_info_sub = rospy.Subscriber("/camera/left/rect/info", CameraInfo, self._on_cam_info, queue_size=2)
        self.cam_img_sub = rospy.Subscriber(
            "/camera/left/rect/image", Image, self._on_cam_image, queue_size=1, buff_size=4 * 1024 * 1024
        )
        self.gait_sub = rospy.Subscriber("/robot_gait_state", Int32, self._on_gait_state, queue_size=5)
        self.loc_err_sub = rospy.Subscriber(
            "/localization_status/matching_error", Float64MultiArray, self._on_loc_matching_err, queue_size=5
        )
        self.cloud_sub = rospy.Subscriber(
            args.topic, PointCloud2, self._on_dog_cloud, queue_size=1, buff_size=16 * 1024 * 1024
        )
        self.js_lock = threading.Lock()
        self.latest_joint_states = None  # (names, positions)
        self.js_sub = rospy.Subscriber("/joint_states", JointState, self._on_joint_states, queue_size=5)

        self.battery_subs = [
            rospy.Subscriber(
                topic,
                rospy.AnyMsg,
                self._battery,
                callback_args="battery_voltage" if "voltage" in topic else "battery_level",
                queue_size=1,
            )
            for topic in ("/battery_level", "/battery/level", "/battery/voltage")
        ]
        threading.Thread(target=self.monitor, daemon=True).start()

    def _battery(self, msg, key):
        try:
            from roslib.message import get_message_class

            obj = get_message_class(msg._connection_header["type"])()
            obj.deserialize(msg._buff)
            value = getattr(obj, "data", None)
            if value is None:
                value = obj.percentage * 100 if key == "battery_level" else obj.voltage
            value = float(value)
            if math.isfinite(value) and value >= 0:
                self.battery[key] = (time.monotonic(), value)
        except Exception:
            pass

    def monitor(self):
        next_probe = 0
        next_sample = 0
        while self.running:
            now = time.monotonic()
            if now >= next_sample:
                next_sample = now + 1
                temps = []
                for path in Path("/sys/class/thermal").glob("thermal_zone*/temp"):
                    try:
                        temps.append(int(path.read_text()) / 1000)
                    except (OSError, ValueError):
                        pass
                with self.dog_lock:
                    ticks = list(self.ticks)
                hz = (
                    (len(ticks) - 1) / max(0.001, ticks[-1] - ticks[0])
                    if ticks and now - ticks[-1] < 1
                    else 0
                )
                self.health.update(
                    cpu_temp_c=max(temps, default=None),
                    cpu_load=round(os.getloadavg()[0], 2),
                    dog_lidar_hz=round(hz, 2),
                )
            if now >= next_probe:
                next_probe = now + 1.5
                try:
                    with socket.create_connection((self.args.uav_host, 22), timeout=0.4):
                        self.health["uav_tcp_reachable"] = True
                except OSError:
                    self.health["uav_tcp_reachable"] = False
            time.sleep(0.1)

    def telemetry(self, uav, now, scan):
        st = uav.statuses or {}
        lidar = st.get("lidar", {})
        cloud = uav.cloud
        odom = (cloud.metadata.get("odom") or {}) if cloud else {}
        data = self.health.copy()
        feedback = st.get("config", {})
        applied = feedback.get("settings") or {}
        data["uav_config_state"] = feedback.get("state")
        data["uav_config_error"] = feedback.get("error")
        if applied and feedback.get("state") == "applied":
            if any(applied.get(k) != v for k, v in self.uav_settings().items()):
                data["uav_config_state"] = "pending"
        for key in ("battery_level", "battery_voltage"):
            stamp, value = self.battery.get(key, (-1e9, None))
            data[key] = value if now - stamp < 10 else None
        data.update(
            pose_valid=bool(scan and scan[4] and now - scan[3] < 0.5),
            uav_lidar_state=lidar.get("state"),
            uav_lidar_backend=lidar.get("backend"),
            uav_lidar_fps=lidar.get("fps"),
            uav_infer_ms=lidar.get("inference_ms"),
            uav_rgb_state=st.get("rgb", {}).get("state"),
            uav_rtt_ms=uav.rtt_ms,
            uav_odom_valid=odom.get("valid", False),
            uav_odom_degenerated=odom.get("degenerated"),
            uav_input_points=len(cloud.value) if cloud else 0,
            uav_clock_synced=bool(cloud and cloud.clock_synchronized),
            uav_reconnect_count=max(0, self.connects - 1),
            uav_last_frame_age_s=max(0, now - cloud.received_monotonic) if cloud else None,
        )
        return data

    def uav_settings(self, max_pts_override=None, credits_override=None):
        uav_max = getattr(self.args, "uav_max_points", 12000)
        default_pts = max(3500, min(14000, int(uav_max) if uav_max > 0 else 6000))
        return dict(
            enabled=self.uav_detect_enabled,
            map_stream=True,
            rgb_stream=False,
            stream_credits=int(credits_override if credits_override is not None else 2),
            max_cloud_points=int(max_pts_override if max_pts_override is not None else default_pts),
            lidar_backend=self.args.uav_lidar_model,
            lidar_conf=self.args.uav_conf,
        )

    def active_config(self):
        a = self.args
        return dict(
            dog_detect_enabled=self.dog_detect_enabled,
            dog_model=a.model,
            dog_grid=a.grid,
            dog_conf=a.conf,
            dog_detect_hz=a.detect_hz,
            record_enabled=self.recorder is not None,
            uav_link_enabled=self.uav_link_enabled,
            uav_detect_enabled=self.uav_detect_enabled,
            uav_lidar_model=a.uav_lidar_model,
            uav_conf=a.uav_conf,
            dog_max_points=a.dog_max_points,
            uav_max_points=a.uav_max_points,
            stream_hz=a.stream_hz,
            anchor_frozen=bool(self.registration.anchor_frozen),
            shared_map_enabled=bool(self.shared_map_enabled),
        )

    def apply_control(self, obj):
        cmd = obj["cmd"]
        a = self.args
        if cmd == "set_dog_config":
            with self.det_lock:
                a.conf = obj.get("conf", a.conf)
                a.detect_hz = obj.get("detect_hz", a.detect_hz)
                self.dog_detect_enabled = obj.get("enabled", self.dog_detect_enabled)
                if "model" in obj or "grid" in obj:
                    model = obj.get("model", a.model)
                    grid = "320" if model == "centerpoint" else obj.get("grid", a.grid)
                    self._pending_detector_cfg = (model, grid, False)
                    self.dog_model_label = self.label(model, grid, False)
                    a.model, a.grid = model, grid
                if any(k in obj for k in ("enabled", "model", "grid", "conf")):
                    self.dog_error = None
                    self.revision += 1
                    self.latest_dog_raw_boxes_base = []
                    self.latest_dog_tracked = []
                    self.latest_dog_infer_ms = 0
                    self.fuser = GlobalAirGroundObjectFuser()
                    self.dog_model_state = "loading" if self.dog_detect_enabled else "paused"
            if obj.get("record_enabled") and not self.recorder:
                self.recorder = JointSessionRecorder(Path(a.record_dir), self.dog_model_label, a.uav_host)
            elif obj.get("record_enabled") is False and self.recorder:
                self.recorder.close()
                self.recorder = None
        elif cmd in ("set_uav_config", "reconnect_uav"):
            self.uav_link_enabled = obj.get("link_enabled", self.uav_link_enabled) or cmd == "reconnect_uav"
            self.uav_detect_enabled = obj.get("enabled", self.uav_detect_enabled)
            a.uav_lidar_model = obj.get("lidar_backend", a.uav_lidar_model)
            a.uav_conf = obj.get("lidar_conf", a.uav_conf)
            self._uav_config_sent = False
            self._latest_uav_obs = ()
            self.fuser.invalidate_uav()
            if not self.uav_link_enabled or cmd == "reconnect_uav":
                self.disconnect()
        elif cmd == "set_stream_budget":
            for key in ("dog_max_points", "uav_max_points", "stream_hz"):
                if key in obj:
                    setattr(a, key, obj[key])
            if "uav_max_points" in obj:
                self._uav_config_sent = False
        elif cmd == "clear_trails":
            self._dog_trail.clear()
            self._uav_trail.clear()
            self._dog_distance_m = self._uav_distance_m = 0.0
        elif cmd == "set_anchor_lock":
            self.registration.set_anchor_frozen(obj.get("frozen", False))
        elif cmd == "set_shared_map":
            self.shared_map_enabled = bool(obj.get("enabled", True))
        elif cmd == "clear_shared_map":
            self.shared_map.clear()
        elif cmd == "realign":
            self._last_valid_uav_cloud = None
            self.registration.reseed()
        elif cmd == "coarse":
            self.registration.reseed(
                yaw_transform(x=obj.get("x", 1.0), y=obj.get("y", 0.0), yaw_deg=obj.get("yaw_deg", 0.0)),
                force=obj.get("force", False),
            )
        elif cmd == "set_dataset_record":
            self._handle_dataset_record_cmd(obj)

    def _build_dog_calibration_snapshot(self) -> dict:
        with self._calib_lock:
            static_tfs = dict(self._static_tfs)
            cam_info = dict(self._camera_left_info) if self._camera_left_info else None
        looked_up = {}
        for parent, child in (("base_link", "lidar_link"), ("base_link", "imu_link"), ("base_link", "camera_left")):
            try:
                tr = self.tf_buffer.lookup_transform(parent, child, rospy.Time(0))
                t, q = tr.transform.translation, tr.transform.rotation
                looked_up["%s->%s" % (parent, child)] = {
                    "xyz": [float(t.x), float(t.y), float(t.z)],
                    "quat_xyzw": [float(q.x), float(q.y), float(q.z), float(q.w)],
                }
            except Exception:
                pass
        return {
            "tf_static": static_tfs,
            "tf_lookup": looked_up,
            "camera_left_rect_info": cam_info,
            "dog_detector_model": self.dog_model_label,
            "uav_host": self.args.uav_host,
        }

    def _handle_dataset_record_cmd(self, obj: dict):
        want_active = bool(obj.get("active", False))
        if not want_active:
            self._pending_sync_session = None
            if self.uav_client is not None:
                try:
                    self.uav_client.send({"cmd": "set_record", "active": False})
                except Exception:
                    pass
            self.dataset_recorder.stop()
            return

        uav_snap = self.uav_client.latest.read() if self.uav_client is not None else None
        if uav_snap is None or uav_snap.state != "connected":
            self._pending_sync_session = None
            self.dataset_recorder.abort("无人机未连接，无法开启双端同步采集")
            return

        raw_tag = str(obj.get("tag") or "capture").strip() or "capture"
        session_id = "%s_%s" % (datetime.now().strftime("%Y%m%d_%H%M%S"), raw_tag)
        save_images = bool(obj.get("save_images", True))
        try:
            self.dataset_recorder.arm(
                session_id,
                save_images=save_images,
                calibration_info=self._build_dog_calibration_snapshot(),
            )
        except Exception as exc:
            self._pending_sync_session = None
            self.dataset_recorder.abort("机器狗开启采集失败: " + str(exc))
            return

        self._pending_sync_session = (session_id, time.monotonic())
        try:
            self.uav_client.send(
                {
                    "cmd": "set_record",
                    "active": True,
                    "session_id": session_id,
                    "save_images": save_images,
                }
            )
            self.uav_client.send(self.uav_client.clock.ping(time.monotonic()))
        except Exception as exc:
            self._pending_sync_session = None
            self.dataset_recorder.abort("向无人机发送同步采集指令失败: " + str(exc))

    def _on_uav_packet(self, channel: int, payload: bytes, when_mono: float, snapshot: UavSnapshot):
        if channel != UAV_CH_STATUS:
            return
        try:
            data = json.loads(payload)
        except Exception:
            return
        model = data.get("model")
        state = data.get("state")
        if model == "clock" and state == "pong":
            if self.dataset_recorder.state in ("arming", "recording"):
                self.dataset_recorder.record_clock_pong(
                    time.time_ns(),
                    int(round(when_mono * 1e9)),
                    int(data.get("aircraft_ns") or 0),
                    snapshot.rtt_ms,
                )
        elif model == "recorder":
            pending = self._pending_sync_session
            if pending is not None and data.get("session_id") == pending[0]:
                if state == "recording":
                    self._pending_sync_session = None
                    if self.dataset_recorder.open_gate(data, uav_rtt_ms=snapshot.rtt_ms):
                        sys.stderr.write(
                            "[x30_joint] DUAL-END DATASET RECORDING STARTED: %s (handshake=%.2fms)\n"
                            % (pending[0], self.dataset_recorder.handshake_ms)
                        )
                        sys.stderr.flush()
                elif state == "error":
                    self._pending_sync_session = None
                    self.dataset_recorder.abort(
                        "无人机开启采集失败: " + str(data.get("error") or "未知错误")
                    )

    def dataset_recorder_meta(self, uav: UavSnapshot) -> dict:
        dog_st = self.dataset_recorder.status_dict()
        uav_rec = dict((uav.statuses or {}).get("recorder", {})) if (uav and uav.statuses) else {}
        uav_st = {
            "state": uav_rec.get("state", "offline" if (not uav or uav.state != "connected") else "idle"),
            "session_id": uav_rec.get("session_id", ""),
            "frames": int(uav_rec.get("frames", 0)),
            "imu_count": int(uav_rec.get("imu_count", 0)),
            "odom_count": int(uav_rec.get("odom_count", 0)),
            "images": int(uav_rec.get("images", 0)),
            "bytes": int(uav_rec.get("bytes", 0)),
            "dropped": int(uav_rec.get("dropped", 0)),
            "free_gb": uav_rec.get("free_gb"),
            "error": uav_rec.get("error", ""),
        }
        overall = dog_st["state"]
        err = dog_st["error"] or (uav_st["error"] if uav_st["state"] == "error" else "")
        return {
            "state": overall,
            "active": overall in ("arming", "recording"),
            "session_id": dog_st["session_id"],
            "save_images": dog_st["save_images"],
            "handshake_ms": dog_st["handshake_ms"],
            "error": err,
            "dog": dog_st,
            "uav": uav_st,
        }

    def disconnect(self):
        old, self.uav_client = self.uav_client, None
        if old:
            threading.Thread(target=old.close, kwargs={"timeout": 2.0}, daemon=True).start()
        self._last_uav_stamp_ns = self._world_from_uav_ground = None
        self._latest_uav_obs = ()
        self.fuser.invalidate_uav()
        threading.Thread(target=self.registration.close, daemon=True).start()
        self.registration = RegistrationEngine(reference=self.reference, stationary=self.args.uav_stationary)

    @staticmethod
    def label(model, grid, fp32):
        if model == "centerpoint":
            return "centerpoint:320x320_fp32"
        return "pointpillars:{}x{}_{}".format(grid, 168 if grid == "320" else 136, "fp32" if fp32 else "int8")

    def load_detector(self, cfg):
        model, grid, fp32 = cfg
        path = Path(self.args.model_dir)
        if model == "centerpoint":
            return OpenVinoCenterPointDetector(path, grid_hw=320, num_threads=self.args.threads)
        return OpenVinoPointPillarsDetector(
            path,
            grid_hw=(320, 168) if grid == "320" else (256, 136),
            use_int8=not fp32,
            num_threads=self.args.threads,
        )

    def _write_packet(self, data: bytes):
        if self.out is None:
            return
        with self.out_lock:
            self.out.write(data)
            self.out.flush()

    def _on_odom(self, msg: Odometry):
        stamp_ns = int(msg.header.stamp.to_nsec())
        if stamp_ns <= 0:
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        xyz = [float(p.x), float(p.y), float(p.z)]
        quat = [float(q.x), float(q.y), float(q.z), float(q.w)]
        with self.odom_lock:
            self.latest_odom = (stamp_ns, xyz, quat)
        if self.dataset_recorder.gate_open:
            lv = msg.twist.twist.linear
            av = msg.twist.twist.angular
            self.dataset_recorder.record_odom_sample(
                "odom",
                stamp_ns,
                time.monotonic(),
                xyz,
                quat,
                (lv.x, lv.y, lv.z),
                (av.x, av.y, av.z),
            )

    def _on_leg_odom(self, msg: Odometry):
        if not self.dataset_recorder.gate_open:
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        lv = msg.twist.twist.linear
        av = msg.twist.twist.angular
        self.dataset_recorder.record_odom_sample(
            "leg_odom",
            int(msg.header.stamp.to_nsec()),
            time.monotonic(),
            (p.x, p.y, p.z),
            (q.x, q.y, q.z, q.w),
            (lv.x, lv.y, lv.z),
            (av.x, av.y, av.z),
        )

    def _on_imu(self, msg: Imu):
        if not self.dataset_recorder.gate_open:
            return
        q = msg.orientation
        g = msg.angular_velocity
        a = msg.linear_acceleration
        self.dataset_recorder.record_imu(
            int(msg.header.stamp.to_nsec()),
            time.monotonic_ns(),
            (q.x, q.y, q.z, q.w),
            (g.x, g.y, g.z),
            (a.x, a.y, a.z),
        )

    def _on_tf_static(self, msg: TFMessage):
        with self._calib_lock:
            for tr in getattr(msg, "transforms", ()):
                parent = str(tr.header.frame_id).lstrip("/")
                child = str(tr.child_frame_id).lstrip("/")
                t = tr.transform.translation
                q = tr.transform.rotation
                self._static_tfs["%s->%s" % (parent, child)] = {
                    "xyz": [float(t.x), float(t.y), float(t.z)],
                    "quat_xyzw": [float(q.x), float(q.y), float(q.z), float(q.w)],
                }

    def _on_cam_info(self, msg: CameraInfo):
        with self._calib_lock:
            if self._camera_left_info is not None:
                return
            self._camera_left_info = {
                "frame_id": str(msg.header.frame_id),
                "width": int(msg.width),
                "height": int(msg.height),
                "distortion_model": str(msg.distortion_model),
                "K": [float(v) for v in msg.K],
                "D": [float(v) for v in msg.D],
                "R": [float(v) for v in msg.R],
                "P": [float(v) for v in msg.P],
            }

    def _on_cam_image(self, msg: Image):
        mono_s = time.monotonic()
        if not self.dataset_recorder.wants_image_now(mono_s):
            return
        cv_img = ros_image_to_cv2(msg)
        if cv_img is not None:
            self.dataset_recorder.record_camera_image(
                cv_img, int(msg.header.stamp.to_nsec()), mono_s, str(msg.encoding)
            )

    def _on_gait_state(self, msg: Int32):
        if not self.dataset_recorder.gate_open:
            return
        self.dataset_recorder.record_aux_event("gait_state", {"state": int(msg.data)})

    def _on_loc_matching_err(self, msg: Float64MultiArray):
        if not self.dataset_recorder.gate_open:
            return
        self.dataset_recorder.record_aux_event(
            "loc_matching_error", {"data": [round(float(x), 6) for x in getattr(msg, "data", ())]}
        )

    def _on_joint_states(self, msg: JointState):
        names = list(msg.name)
        positions = [float(v) for v in msg.position]
        with self.js_lock:
            self.latest_joint_states = (names, positions)
        if self.dataset_recorder.gate_open:
            self.dataset_recorder.record_joint_states(
                int(msg.header.stamp.to_nsec()),
                time.monotonic(),
                names,
                positions,
                getattr(msg, "velocity", ()),
                getattr(msg, "effort", ()),
            )

    def _lookup_dog_transforms(self, scan_end_ns: int):
        """Return (pose_valid, xyz_base, quat_base, T_map_from_lidar, T_map_from_base)."""
        t_query = (
            rospy.Time(scan_end_ns // 1_000_000_000, scan_end_ns % 1_000_000_000)
            if scan_end_ns > 0
            else rospy.Time(0)
        )
        T_base_lidar = np.eye(4)
        try:
            tr_bl = self.tf_buffer.lookup_transform("base_link", "lidar_link", rospy.Time(0))
            tl, ql = tr_bl.transform.translation, tr_bl.transform.rotation
            T_base_lidar = pose_to_matrix([tl.x, tl.y, tl.z], [ql.x, ql.y, ql.z, ql.w])
        except Exception:
            pass

        for t_try, dur in ((t_query, rospy.Duration(0.012)), (rospy.Time(0), rospy.Duration(0.0))):
            try:
                tr = self.tf_buffer.lookup_transform("map", "base_link", t_try, dur)
                t, q = tr.transform.translation, tr.transform.rotation
                xyz = [float(t.x), float(t.y), float(t.z)]
                quat = [float(q.x), float(q.y), float(q.z), float(q.w)]
                T_map_base = pose_to_matrix(xyz, quat)
                return True, xyz, quat, T_map_base @ T_base_lidar, T_map_base
            except Exception:
                continue

        with self.odom_lock:
            odom = self.latest_odom
        if odom is not None:
            _, xyz, quat = odom
            T_map_base = pose_to_matrix(xyz, quat)
            return True, xyz, quat, T_map_base @ T_base_lidar, T_map_base

        return False, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], T_base_lidar, np.eye(4)

    def _on_dog_cloud(self, msg: PointCloud2):
        recv_mono = time.monotonic()
        try:
            xyzit, scan_base_ns, scan_end_ns = extract_xyzit_and_end_ns(msg)
            xyzi = np.ascontiguousarray(xyzit[:, :4], dtype=np.float32)
        except Exception as exc:
            sys.stderr.write(f"[x30_joint] extract error: {exc}\n")
            return
        header_ns = int(msg.header.stamp.to_nsec())
        pose_valid, xyz, quat, T_map_lidar, T_map_base = self._lookup_dog_transforms(scan_end_ns)
        scan = (
            xyzi,
            scan_end_ns,
            header_ns,
            recv_mono,
            pose_valid,
            xyz,
            quat,
            T_map_lidar,
            T_map_base,
        )
        with self.dog_lock:
            self.ticks.append(recv_mono)
            self.latest_dog_scan = scan
        with self.infer_cond:
            self.latest_infer_scan = scan
            self.infer_cond.notify_all()

        if self.dataset_recorder.gate_open:
            with self.det_lock:
                dog_tracked = list(self.latest_dog_tracked)
                dog_raw_base = [
                    [round(float(v), 4) for v in b7] + [round(float(sc), 4)]
                    for b7, sc, st_m in self.latest_dog_raw_boxes_base
                    if recv_mono - st_m <= 0.75
                ]
                dog_infer_ms = round(float(self.latest_dog_infer_ms), 2)
                floor_z = round(float(self.latest_floor_z), 4)
                floor_state = self.latest_floor_state
            with self._joint_ctx_lock:
                jctx = dict(self._latest_joint_ctx)
            T_w_base = jctx["T_world_from_map"] @ T_map_base
            w_xyz, w_quat, w_rpy = matrix_to_xyz_quat(T_w_base)
            tracked_ser = []
            for trk in dog_tracked:
                if isinstance(trk, dict):
                    tracked_ser.append(trk)
                elif hasattr(trk, "__dict__"):
                    tracked_ser.append({k: v for k, v in trk.__dict__.items() if not k.startswith("_")})
            frame_meta = {
                "header_ns": header_ns,
                "scan_base_ns": scan_base_ns,
                "scan_end_ns": scan_end_ns,
                "orig_frame_id": str(msg.header.frame_id),
                "pose_valid": bool(pose_valid),
                "T_map_from_base": {
                    "xyz": [round(v, 5) for v in xyz],
                    "quat_xyzw": [round(v, 6) for v in quat],
                    "matrix_4x4": np.round(T_map_base, 6).tolist(),
                },
                "T_map_from_lidar": np.round(T_map_lidar, 6).tolist(),
                "T_world_from_base": {
                    "xyz": [round(v, 5) for v in w_xyz],
                    "quat_xyzw": [round(v, 6) for v in w_quat],
                    "rpy_deg": w_rpy,
                },
                "floor_z_m": floor_z,
                "floor_state": floor_state,
                "online_dog_detection": {
                    "enabled": bool(self.dog_detect_enabled),
                    "model": self.dog_model_label,
                    "conf_thresh": float(self.args.conf),
                    "infer_ms": dog_infer_ms,
                    "raw_boxes_base": dog_raw_base,
                    "tracked_boxes": tracked_ser,
                },
                "online_air_ground_registration": {
                    "uav_state": jctx["uav_state"],
                    "registration_state": jctx["registration_state"],
                    "alignment": jctx["alignment"],
                    "T_world_from_uav_ground": jctx["T_world_from_uav_ground"],
                    "uav_pose_world": jctx["uav_pose_world"],
                },
                "online_global_fused_targets": jctx["fused_targets"],
            }
            self.dataset_recorder.record_lidar_frame(xyzit, frame_meta)

    def dog_inference_loop(self):
        try:
            os.nice(15)
        except Exception:
            pass
        try:
            if hasattr(os, "sched_setaffinity") and self.args.pin_cpus:
                cpus = {int(c) for c in self.args.pin_cpus.split(",") if c.strip()}
                if cpus:
                    os.sched_setaffinity(0, cpus)
        except Exception:
            pass

        last_rev = -1
        while self.running and not rospy.is_shutdown():
            with self.det_lock:
                rev = self.revision
                cfg = self._pending_detector_cfg
                enabled = self.dog_detect_enabled
                conf = self.args.conf
            if not enabled:
                time.sleep(0.15)
                continue
            if rev != last_rev:
                self.dog_tracker = PedestrianTracker3D(
                    assoc_gate_m=1.4, max_coast_s=0.8, min_hits=self.args.min_hits
                )
                last_rev = rev
            if cfg:
                try:
                    detector = self.load_detector(cfg)
                except Exception as exc:
                    print("Detector load failed:", exc, file=sys.stderr)
                    with self.det_lock:
                        if rev == self.revision:
                            self.dog_error = str(exc)[:240]
                            self.dog_model_state = "error"
                            self.dog_detect_enabled = False
                    continue
                with self.det_lock:
                    if rev != self.revision:
                        continue
                    self.detector = detector
                    self._pending_detector_cfg = None
            with self.det_lock:
                if rev != self.revision:
                    continue
                self.dog_model_state = "running"
            min_period_s = 1.0 / max(0.5, self.args.detect_hz)
            t_start = time.monotonic()
            with self.infer_cond:
                if self.latest_infer_scan is None:
                    self.infer_cond.wait(timeout=0.15)
                    continue
                scan = self.latest_infer_scan
                self.latest_infer_scan = None

            try:
                xyzi, scan_end_ns, _, recv_mono, pose_valid, xyz, quat, _, _ = scan
                t0 = time.monotonic()
                now_stamp_s = (scan_end_ns * 1e-9) if scan_end_ns > 0 else recv_mono
                ground_xyzi, r_lvl_base, floor_z, floor_state = self.normalizer.process(
                    xyzi, quat if pose_valid else None, now_s=t0
                )
                if floor_state != "INVALID" and len(ground_xyzi) >= 20:
                    boxes_g = self.detector.detect_ground(
                        ground_xyzi,
                        confidence=min(0.20, conf * 0.7),
                        min_points_in_box=self.args.min_box_points,
                    )
                    strong_mask = boxes_g[:, 7] >= conf if len(boxes_g) > 0 else np.zeros(0, dtype=bool)
                    strong_boxes_g = boxes_g[strong_mask] if len(boxes_g) > 0 else boxes_g
                    pt_counts = (
                        count_points_in_boxes(ground_xyzi[:, :3], strong_boxes_g)
                        if len(strong_boxes_g) > 0
                        else []
                    )
                else:
                    boxes_g = np.empty((0, 8), dtype=np.float32)
                    strong_boxes_g = boxes_g
                    pt_counts = []

                tracked = self.dog_tracker.update(
                    strong_boxes_g, pt_counts, now_stamp_s, r_lvl_base, floor_z, pose_valid, xyz, quat
                )

                # Convert all candidate boxes_g (including weak boxes for cross-platform cooperative rescue) to base_link
                r_base_lvl = r_lvl_base.T
                raw_base = []
                for row in boxes_g:
                    xg, yg, zg, dx, dy, dz, yaw_g, score = [float(v) for v in row]
                    p_lvl = np.array([xg, yg, zg + floor_z], dtype=np.float64)
                    p_base = r_base_lvl @ p_lvl
                    dir_base = r_base_lvl @ np.array(
                        [math.cos(yaw_g), math.sin(yaw_g), 0.0], dtype=np.float64
                    )
                    yaw_base = math.atan2(float(dir_base[1]), float(dir_base[0]))
                    raw_base.append(
                        (
                            (float(p_base[0]), float(p_base[1]), float(p_base[2]), dx, dy, dz, yaw_base),
                            score,
                            recv_mono,
                        )
                    )

                infer_ms = (time.monotonic() - t0) * 1000.0
                self.detect_seq += 1
                with self.det_lock:
                    if self.revision != rev:
                        continue
                    self.latest_dog_tracked = tracked
                    self.latest_dog_raw_boxes_base = raw_base
                    self.latest_dog_infer_ms = infer_ms
                    self.latest_floor_z = floor_z
                    self.latest_floor_state = floor_state

            except Exception as exc:
                print("Detector failed:", exc, file=sys.stderr)
                with self.det_lock:
                    if rev == self.revision:
                        self.dog_error = str(exc)[:240]
                        self.dog_model_state = "error"
                        self.dog_detect_enabled = False
                        self.latest_dog_raw_boxes_base = []
                        self.latest_dog_tracked = []
                continue
            elapsed = time.monotonic() - t_start
            if elapsed < min_period_s:
                time.sleep(min_period_s - elapsed)

    def _ensure_uav_connected(self, now: float) -> UavSnapshot:
        if not self.uav_link_enabled:
            return UavSnapshot(state="paused")
        if self.uav_client is None:
            self.connects += 1
            self.uav_client = UavStreamClient(
                self.ssh_opts, packet_sink=self._on_uav_packet, decode_images=False
            )
            self._uav_config_sent = False
            self._last_uav_connect_try = now
            self._lock_started_mono = now
            self.uav_client.start()
            return self.uav_client.latest.read()

        snap = self.uav_client.latest.read()
        if snap.state in ("disconnect", "error") and (now - self._last_uav_connect_try) >= 2.5:
            sys.stderr.write(
                f"[x30_joint] AMOV state={snap.state} ({snap.message}); reconnecting to {self.args.uav_host}...\n"
            )
            sys.stderr.flush()
            self.disconnect()
            return self._ensure_uav_connected(now)

        if snap.state == "connected" and not self._uav_config_sent:
            try:
                cfg = self.uav_settings()
                self.uav_client.send(dict(cmd="set_config", **cfg))
                self._uav_config_sent = True
                self._active_uav_tier = (cfg["max_cloud_points"], cfg["stream_credits"])
                self._last_tier_switch_mono = now
                sys.stderr.write(
                    f"[x30_joint] Connected to AMOV ({self.args.uav_host}) P45E v2.1; enabled map_stream + {self.args.uav_lidar_model}\n"
                )
                sys.stderr.flush()
            except Exception as exc:
                sys.stderr.write(f"[x30_joint] Failed sending set_config to AMOV: {exc}\n")
        elif snap.state == "connected" and getattr(self, "_uav_config_sent", False):
            # Adaptive wireless point-budget throttling during ANCHORED separation or degraded Wi-Fi
            age_s = (now - snap.cloud.received_monotonic) if snap.cloud is not None else 0.0
            rtt = snap.rtt_ms if snap.rtt_ms is not None else 0.0
            weak_link = rtt > 35.0 or age_s > 0.32
            if self.registration.anchored and (self.registration.state == "ANCHORED" or weak_link):
                want_tier = (1600 if weak_link else 3600, 1 if weak_link else 2)
            elif weak_link:
                want_tier = (4200, 1)
            else:
                base_cfg = self.uav_settings()
                want_tier = (base_cfg["max_cloud_points"], 2)
            if (
                want_tier != getattr(self, "_active_uav_tier", None)
                and (now - getattr(self, "_last_tier_switch_mono", -1e9)) >= 2.5
            ):
                try:
                    self.uav_client.send(
                        dict(
                            cmd="set_config",
                            **self.uav_settings(max_pts_override=want_tier[0], credits_override=want_tier[1]),
                        )
                    )
                    self._active_uav_tier = want_tier
                    self._last_tier_switch_mono = now
                except Exception:
                    pass
        return snap

    def _downsample_cloud(
        self, pts: np.ndarray, max_pts: int, max_r: float = 45.0, center_xy=None
    ) -> np.ndarray:
        if pts is None or len(pts) == 0 or max_pts <= 0:
            return np.empty((0, 4), dtype=np.float32)
        valid = np.isfinite(pts[:, :3]).all(axis=1)
        if max_r > 0:
            cx, cy = (float(center_xy[0]), float(center_xy[1])) if center_xy is not None else (0.0, 0.0)
            dx = pts[:, 0] - cx
            dy = pts[:, 1] - cy
            valid &= (dx * dx + dy * dy <= max_r * max_r) & (pts[:, 2] >= -2.5) & (pts[:, 2] <= 25.0)
        roi = pts[valid]
        if len(roi) > max_pts:
            step = max(1, len(roi) // max_pts)
            roi = roi[::step][:max_pts]
        if roi.shape[1] == 3:
            roi = np.column_stack((roi, np.zeros(len(roi), dtype=np.float32)))
        return np.ascontiguousarray(roi[:, :4], dtype=np.float32)

    def _compose_wire_cloud(
        self, live_pts: np.ndarray, source: str, max_pts: int, local_r: float, center_xy
    ) -> np.ndarray:
        if max_pts <= 0:
            return np.empty((0, 4), dtype=np.float32)
        if not self.shared_map_enabled:
            return self._downsample_cloud(live_pts, max_pts, local_r, center_xy=center_xy)
        map_pts = self.shared_map.points(source)
        if len(map_pts) == 0:
            return self._downsample_cloud(live_pts, max_pts, local_r, center_xy=center_xy)
        live_budget = int(max_pts * 0.68) if (live_pts is not None and len(live_pts) > 0) else 0
        live_sel = self._downsample_cloud(live_pts, live_budget, local_r, center_xy=center_xy)
        rem_budget = max_pts - len(live_sel)
        if rem_budget <= 0:
            return live_sel
        if center_xy is not None and len(live_sel) > 0:
            cx, cy = float(center_xy[0]), float(center_xy[1])
            far_mask = (map_pts[:, 0] - cx) ** 2 + (map_pts[:, 1] - cy) ** 2 > 36.0
            far_map = map_pts[far_mask]
        else:
            far_map = map_pts
        if len(far_map) == 0:
            return live_sel
        if len(far_map) > rem_budget:
            step = max(1, len(far_map) // rem_budget)
            far_map = far_map[::step][:rem_budget]
        if len(live_sel) == 0:
            return np.ascontiguousarray(far_map[:, :4], dtype=np.float32)
        return np.ascontiguousarray(np.concatenate((live_sel, far_map[:, :4]), axis=0), dtype=np.float32)

    def joint_coordinator_loop(self):
        period_s = 1.0 / max(2.0, float(self.args.stream_hz))
        last_dog_recv = None
        last_log = time.monotonic()

        while self.running and not rospy.is_shutdown():
            t0 = time.monotonic()
            for _ in range(64):
                try:
                    self.apply_control(self.commands.get_nowait())
                except queue.Empty:
                    break
                except Exception as exc:
                    print("Control failed:", exc, file=sys.stderr)
            period_s = 1.0 / max(2.0, self.args.stream_hz)
            uav = self._ensure_uav_connected(t0)

            pending_sync = self._pending_sync_session
            if pending_sync is not None:
                exp_sid, armed_t = pending_sync
                uav_rec_st = dict((uav.statuses or {}).get("recorder", {}))
                if uav_rec_st.get("session_id") == exp_sid and uav_rec_st.get("state") == "recording":
                    self._pending_sync_session = None
                    if self.dataset_recorder.open_gate(uav_rec_st, uav_rtt_ms=uav.rtt_ms):
                        sys.stderr.write(
                            "[x30_joint] DUAL-END DATASET RECORDING STARTED: %s (handshake=%.2fms)\n"
                            % (exp_sid, self.dataset_recorder.handshake_ms)
                        )
                        sys.stderr.flush()
                elif uav_rec_st.get("session_id") == exp_sid and uav_rec_st.get("state") == "error":
                    self._pending_sync_session = None
                    self.dataset_recorder.abort(
                        "无人机开启采集失败: " + str(uav_rec_st.get("error") or "未知错误")
                    )
                elif uav.state != "connected":
                    self._pending_sync_session = None
                    self.dataset_recorder.abort("握手期间无人机连接中断，已取消双端采集")
                elif (t0 - armed_t) > 4.5:
                    self._pending_sync_session = None
                    if self.uav_client is not None:
                        try:
                            self.uav_client.send({"cmd": "set_record", "active": False})
                        except Exception:
                            pass
                    self.dataset_recorder.abort("等待无人机同步启动超时 (>4.5s)，请先同步机载脚本")

            with self.dog_lock:
                dog_scan = self.latest_dog_scan
            with self.det_lock:
                dog_tracked = list(self.latest_dog_tracked)
                dog_raw_base = list(self.latest_dog_raw_boxes_base)
                dog_infer_ms = self.latest_dog_infer_ms
                floor_z = self.latest_floor_z
                floor_state = self.latest_floor_state
            with self.js_lock:
                js = self.latest_joint_states
                dog_js = (list(js[0]), [float(v) for v in js[1]]) if js else ([], [])

            # 1. Update Dog static reference map in X30's SLAM map frame
            dog_pts_world = np.empty((0, 4), dtype=np.float32)
            T_world_from_base = np.eye(4)
            dog_raw_count = 0

            if dog_scan is not None:
                (
                    xyzi,
                    scan_end_ns,
                    header_ns,
                    recv_mono,
                    pose_valid,
                    xyz_b,
                    quat_b,
                    T_map_lidar,
                    T_map_base,
                ) = dog_scan
                if not self.dog_detect_enabled and recv_mono != last_dog_recv:
                    _, _, floor_z, floor_state = self.preview_normalizer.process(
                        xyzi, quat_b if pose_valid else None, now_s=t0
                    )
                    with self.det_lock:
                        self.latest_floor_z, self.latest_floor_state = floor_z, floor_state
                dog_raw_count = int(len(xyzi))
                pts_map = transform_points(T_map_lidar, xyzi)
                boxes_map = [
                    transformed_box(b7, T_map_base) for b7, sc, _ in dog_raw_base if sc >= self.args.conf
                ]

                if recv_mono != last_dog_recv:
                    last_dog_recv = recv_mono
                    if not self.reference.ready:
                        if self.reference.add(pts_map, boxes_map):
                            n_ref = len(self.reference.target) if self.reference.target is not None else 0
                            sys.stderr.write(
                                f"[x30_joint] Dog 360-deg static reference READY ({n_ref} pts)\n"
                            )
                            sys.stderr.flush()

                T_world_from_map = (
                    self.reference.world_from_lidar
                    if self.reference.ready and self.reference.world_from_lidar is not None
                    else rigid(None, [0.0, 0.0, -floor_z])
                )
                T_world_from_base = T_world_from_map @ T_map_base
                T_world_from_lidar = T_world_from_map @ T_map_lidar
                dog_pts_world = transform_points(T_world_from_lidar, xyzi)
                boxes_world_dog = [
                    transformed_box(b7, T_world_from_base)
                    for b7, sc, _ in dog_raw_base
                    if sc >= self.args.conf
                ]
                if pose_valid and self.reference.ready and not getattr(self, "_extending_ref", False):
                    cx, cy = float(T_world_from_base[0, 3]), float(T_world_from_base[1, 3])
                    lx, ly = getattr(self.reference, "_last_extend_xy", (0.0, 0.0))
                    if math.hypot(cx - lx, cy - ly) >= 2.8:
                        self._extending_ref = True
                        pts_copy = dog_pts_world.copy()
                        boxes_copy = list(boxes_world_dog)

                        def _bg_extend(p=pts_copy, b=boxes_copy, c=(cx, cy)):
                            try:
                                self.reference.extend(p, b, center_xy=c, max_points=32000)
                            finally:
                                self._extending_ref = False

                        threading.Thread(target=_bg_extend, daemon=True).start()
                if pose_valid and self.shared_map_enabled:
                    self.shared_map.ingest(
                        "dog", dog_pts_world, boxes_world_dog, T_world_from_base[:3, 3], t0
                    )

            # 2. Tick RegistrationEngine & ingest AMOV cloud (Anchor-and-Hold across separation)
            self.registration.tick(t0)
            raw_uav_frame = uav.cloud if uav.state == "connected" else None
            uav_fresh_obs = raw_uav_frame is not None and (t0 - raw_uav_frame.received_monotonic <= 0.85)
            if not uav_fresh_obs:
                self._latest_uav_obs = ()
                self.fuser.invalidate_uav()

            if raw_uav_frame is not None and raw_uav_frame.source_stamp_ns != self._last_uav_stamp_ns:
                self._last_uav_stamp_ns = raw_uav_frame.source_stamp_ns
                tf_uav = self.registration.add_uav(raw_uav_frame, t0)
                if tf_uav is not None:
                    self._world_from_uav_ground = tf_uav
                    self._last_valid_uav_cloud = raw_uav_frame
                    self._last_valid_uav_mono = t0

            # Keep last valid UAV cloud across brief Wi-Fi jitter (<2.8s) when anchored so orange cloud never flickers
            uav_cloud_frame = (
                raw_uav_frame
                if (raw_uav_frame is not None and t0 - raw_uav_frame.received_monotonic <= 2.8)
                else (
                    self._last_valid_uav_cloud
                    if (self._last_valid_uav_cloud is not None and t0 - self._last_valid_uav_mono <= 2.8)
                    else None
                )
            )

            if self.registration.is_aligned:
                if self._locked_at_mono is None:
                    self._locked_at_mono = t0
                    aln = self.registration.alignment
                    if aln is not None:
                        sys.stderr.write(
                            f"[x30_joint] AIR-GROUND REGISTRATION {self.registration.state} in {t0 - self._lock_started_mono:.2f}s! "
                            f"residual={aln.residual_m*100:.1f}cm inliers={aln.inlier_ratio:.0%}\n"
                        )
                        sys.stderr.flush()
                cur_tf = self.registration.world_from_ground()
                if cur_tf is not None:
                    self._world_from_uav_ground = cur_tf
            else:
                self._locked_at_mono = None
                self._world_from_uav_ground = None
                self._last_valid_uav_cloud = None
                self._latest_uav_obs = ()
                self.fuser.invalidate_uav()
                self._uav_trail.clear()
                self._uav_distance_m = 0.0

            # 3. Transform AMOV live cloud & detections into unified world_dog frame
            uav_pts_world = np.empty((0, 4), dtype=np.float32)
            uav_raw_count = int(len(uav_cloud_frame.value)) if uav_cloud_frame is not None else 0
            uav_pose_world = None
            uav_raw_tracks = []

            if uav_cloud_frame is not None and self._world_from_uav_ground is not None:
                T_w_ug = self._world_from_uav_ground
                uav_pts_world = transform_points(T_w_ug, uav_cloud_frame.value)
                pose_meta = uav_cloud_frame.metadata.get("pose") or {}
                uav_h = float(pose_meta.get("uav_height_m", 0.0))
                lvl_from_lidar = pose_meta.get("level_from_lidar")
                if lvl_from_lidar is not None:
                    r_ll = np.asarray(lvl_from_lidar, dtype=np.float64)
                    if r_ll.shape == (3, 3) and np.isfinite(r_ll).all():
                        T_ug_body = rigid(r_ll, [0.0, 0.0, uav_h])
                    else:
                        T_ug_body = rigid(None, [0.0, 0.0, uav_h])
                else:
                    T_ug_body = rigid(None, [0.0, 0.0, uav_h])
                T_w_uav_body = T_w_ug @ T_ug_body
                uav_body_pos, uav_quat, uav_rpy_deg = matrix_to_xyz_quat(T_w_uav_body)
                if not self._uav_trail:
                    self._uav_trail.append([round(v, 3) for v in uav_body_pos])
                else:
                    step_u = math.dist(self._uav_trail[-1], uav_body_pos)
                    if step_u >= 0.04:
                        if step_u <= 5.0:
                            self._uav_distance_m += step_u
                        self._uav_trail.append([round(v, 3) for v in uav_body_pos])
                uav_pose_world = {
                    "xyz": [round(v, 4) for v in uav_body_pos],
                    "quat_xyzw": [round(v, 5) for v in uav_quat],
                    "rpy_deg": uav_rpy_deg,
                    "distance_m": round(self._uav_distance_m, 2),
                }
                self._latest_uav_obs = (
                    uav_observations(uav_cloud_frame, T_w_ug, uav.rgb, uav.camera)
                    if (self.uav_detect_enabled and uav_fresh_obs)
                    else ()
                )
                uav_boxes_world = []
                for trk in (uav_cloud_frame.metadata.get("tracks_3d", ()) if self.uav_detect_enabled else ()):
                    box = trk.get("box", ())
                    if len(box) >= 7:
                        wb = transformed_box(tuple(box[:7]), T_w_ug)
                        uav_boxes_world.append(wb)
                        uav_raw_tracks.append(
                            {
                                "id": int(trk.get("id", 0)),
                                "score": round(float(trk.get("score", 0.0)), 3),
                                "box_world": [round(float(v), 3) for v in wb],
                            }
                        )
                if uav_fresh_obs and self.shared_map_enabled:
                    self.shared_map.ingest("uav", uav_pts_world, uav_boxes_world, uav_body_pos, t0)

            # 4. Build Dog Observations in world_dog frame & run GlobalAirGroundObjectFuser
            dog_strong_obs = []
            dog_weak_obs = []
            for idx, (b7_base, score, stamp_mono) in enumerate(dog_raw_base):
                if t0 - stamp_mono > 0.65:
                    continue
                wb = transformed_box(b7_base, T_world_from_base)
                obs = Observation(
                    wb, "person", float(score), stamp_mono, "lidar", 0.16, source_id=f"dog{idx}"
                )
                if score >= self.args.conf:
                    dog_strong_obs.append(obs)
                else:
                    dog_weak_obs.append(obs)

            fused_targets = self.fuser.update(
                dog_strong_obs, self._latest_uav_obs, t0, weak_vehicle=dog_weak_obs
            )

            # Serialize fused targets & dog-only tracks
            targets_out = []
            for tgt in fused_targets:
                targets_out.append(
                    {
                        "id": int(tgt.identity),
                        "category": tgt.category,
                        "role": tgt.role,  # CO_OBSERVED / VEHICLE_ONLY / UAV_BLIND_SPOT
                        "badge": format_target_badge(tgt),
                        "confidence": round(float(tgt.confidence), 3),
                        "box_world": [round(float(v), 4) for v in tgt.box],
                        "velocity_xy": [round(float(v), 3) for v in tgt.velocity_xy],
                        "speed_mps": round(float(tgt.speed_mps), 3),
                        "distance_m": round(float(tgt.distance_m), 2),
                        "predicted": bool(tgt.predicted),
                    }
                )

            dog_xyz_w, dog_quat_w, dog_rpy_deg = matrix_to_xyz_quat(T_world_from_base)
            if dog_scan is not None:
                if not self._dog_trail:
                    self._dog_trail.append([round(v, 3) for v in dog_xyz_w])
                else:
                    step_d = math.dist(self._dog_trail[-1], dog_xyz_w)
                    if step_d >= 0.04:
                        if step_d <= 5.0:
                            self._dog_distance_m += step_d
                        self._dog_trail.append([round(v, 3) for v in dog_xyz_w])
            aln = self.registration.alignment
            aln_info = None
            if aln is not None:
                aln_info = {
                    "mode": aln.mode,
                    "anchored": bool(self.registration.anchored),
                    "frozen": bool(self.registration.anchor_frozen),
                    "opportunistic_updates": int(self.registration.opportunistic_updates),
                    "residual_cm": (
                        round(float(aln.residual_m * 100.0), 2) if math.isfinite(aln.residual_m) else 0.0
                    ),
                    "inlier_ratio": round(float(aln.inlier_ratio), 3),
                }

            uav_lidar_st = dict((uav.statuses or {}).get("lidar", {}))
            T_world_from_map_cur = (
                self.reference.world_from_lidar
                if self.reference.ready and self.reference.world_from_lidar is not None
                else rigid(None, [0.0, 0.0, -floor_z])
            )
            with self._joint_ctx_lock:
                self._latest_joint_ctx = {
                    "T_world_from_map": T_world_from_map_cur.copy(),
                    "uav_state": uav.state,
                    "registration_state": self.registration.state,
                    "alignment": aln_info,
                    "T_world_from_uav_ground": (
                        np.round(self._world_from_uav_ground, 6).tolist()
                        if self._world_from_uav_ground is not None
                        else None
                    ),
                    "uav_pose_world": uav_pose_world,
                    "fused_targets": targets_out,
                }
            uav_center_xy = uav_pose_world["xyz"][:2] if uav_pose_world else dog_xyz_w[:2]
            dog_wire = self._compose_wire_cloud(
                dog_pts_world, "dog", self.args.dog_max_points, self.args.max_range_m, dog_xyz_w[:2]
            )
            uav_wire = self._compose_wire_cloud(
                uav_pts_world, "uav", self.args.uav_max_points, self.args.max_range_m, uav_center_xy
            )
            shared_voxels = self.shared_map.counts()

            meta = {
                "mode": "joint_air_ground",
                "frame_id": "map",
                "dog_model_state": self.dog_model_state,
                "dog_model_error": self.dog_error,
                "active_config": self.active_config(),
                "telemetry": self.telemetry(uav, t0, dog_scan),
                "dog_model": self.dog_model_label,
                "dog_infer_ms": round(float(dog_infer_ms), 1),
                "dog_raw_points": dog_raw_count,
                "dog_wire_points": int(len(dog_wire)),
                "dog_floor_z_m": round(float(floor_z), 3),
                "dog_floor_state": floor_state,
                "dog_pose_world": {
                    "xyz": [round(v, 4) for v in dog_xyz_w],
                    "quat_xyzw": [round(v, 5) for v in dog_quat_w],
                    "rpy_deg": dog_rpy_deg,
                    "distance_m": round(self._dog_distance_m, 2),
                },
                "dog_trail": list(self._dog_trail)[-120:],
                "dog_reference_ready": bool(self.reference.ready),
                "dog_reference_frames": int(
                    self.reference.frames if self.reference.ready else len(self.reference.pending)
                ),
                "uav_state": uav.state,
                "uav_message": uav.message,
                "uav_rtt_ms": round(float(uav.rtt_ms), 2) if uav.rtt_ms is not None else None,
                "uav_raw_points": uav_raw_count,
                "uav_wire_points": int(len(uav_wire)),
                "uav_submap_frames": len(self.registration.submap.frames),
                "uav_pose_world": uav_pose_world,
                "uav_trail": list(self._uav_trail)[-80:],
                "uav_infer_ms": uav_lidar_st.get("inference_ms"),
                "uav_raw_tracks": uav_raw_tracks,
                "registration_state": self.registration.state,
                "search_attempts": int(self.registration.search_attempts),
                "alignment": aln_info,
                "shared_map_voxels": shared_voxels,
                "dog_reference_points": int(len(self.reference.target)) if self.reference.target is not None else 0,
                "fused_targets": targets_out,
                "dog_tracked_count": len(dog_tracked),
                "dog_joint_states": dog_js,
                "dataset_recorder": self.dataset_recorder_meta(uav),
                "send_dog_mono_ns": time.monotonic_ns(),
            }

            if self.recorder is not None:
                try:
                    self.recorder.write(
                        {
                            "stamp_ns": time.time_ns(),
                            "active_config": meta["active_config"],
                            "registration_state": self.registration.state,
                            "alignment": aln_info,
                            "dog_pose_world": meta["dog_pose_world"],
                            "uav_pose_world": uav_pose_world,
                            "fused_targets": targets_out,
                        }
                    )
                except (OSError, ValueError) as exc:
                    print("Recording stopped:", exc, file=sys.stderr)
                    self.recorder.close()
                    self.recorder = None

            with self.stream_cond:
                self.latest_joint_packet = (dog_wire, uav_wire, meta)
                self.stream_cond.notify_all()

            if t0 - last_log >= 3.0:
                last_log = t0
                aln_str = (
                    f"res={aln_info['residual_cm']}cm inliers={aln_info['inlier_ratio']*100:.0f}%"
                    if aln_info
                    else "pending"
                )
                sys.stderr.write(
                    f"[x30_joint] reg={self.registration.state}({aln_str}) "
                    f"dog={len(dog_wire)}/{dog_raw_count}pts uav={uav.state}:{len(uav_wire)}/{uav_raw_count}pts "
                    f"(submap={len(self.registration.submap.frames)}, rtt={meta['uav_rtt_ms']}ms) "
                    f"fused_targets={len(targets_out)}\n"
                )
                sys.stderr.flush()

            elapsed = time.monotonic() - t0
            if elapsed < period_s:
                time.sleep(period_s - elapsed)

    def stream_loop(self):
        self._write_packet(
            pack_status(
                {
                    "type": "connected",
                    "mode": "joint_air_ground",
                    "version": 3,
                    "master_host": "x30-perception (192.168.1.106)",
                    "uav_host": self.args.uav_host,
                    "dog_model": self.dog_model_label,
                    "session_dir": str(self.recorder.session_dir) if self.recorder else "",
                    "pid": os.getpid(),
                }
            )
        )
        max_credits = max(1, int(self.args.credits))
        while self.running and not rospy.is_shutdown():
            with self.stream_cond:
                while self.running and (
                    self.latest_joint_packet is None or (self.sent_seq - self.last_acked_seq) >= max_credits
                ):
                    if (
                        (self.sent_seq - self.last_acked_seq) >= max_credits
                        and (time.monotonic() - self.last_client_rx_mono) > 15.0
                    ):
                        sys.stderr.write("[x30_joint] Client ACK timeout (>15s), releasing session and UAV lock\n")
                        sys.stderr.flush()
                        self.shutdown("Client ACK timeout")
                        return
                    self.stream_cond.wait(timeout=0.2)
                    if rospy.is_shutdown():
                        return
                if not self.running:
                    return
                dog_wire, uav_wire, meta = self.latest_joint_packet
                self.latest_joint_packet = None
                self.sent_seq += 1
                seq = self.sent_seq

            meta = dict(meta, seq=seq)
            try:
                self._write_packet(pack_joint_frame(dog_wire, uav_wire, meta))
            except BrokenPipeError:
                break
            except Exception as exc:
                sys.stderr.write(f"[x30_joint] stream pack error: {exc}\n")
                sys.stderr.flush()

    def control_loop(self):
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            self.last_client_rx_mono = time.monotonic()
            try:
                obj = json.loads(line)
            except Exception:
                continue
            if not isinstance(obj, dict):
                continue
            cmd = obj.get("cmd")
            if cmd == "ack":
                ack_seq = obj.get("seq", 0)
                if type(ack_seq) != int or ack_seq > self.sent_seq:
                    continue
                with self.stream_cond:
                    if ack_seq > self.last_acked_seq:
                        self.last_acked_seq = ack_seq
                        self.stream_cond.notify_all()
            elif cmd == "quit":
                self.shutdown("Client requested quit")
                return
            else:
                try:
                    self.commands.put_nowait(validate_control(obj))
                except (ValueError, queue.Full) as exc:
                    print("Rejected control:", exc, file=sys.stderr)
        self.shutdown("Client stdin EOF")

    def shutdown(self, reason: str):
        self.running = False
        self._pending_sync_session = None
        with self.infer_cond:
            self.infer_cond.notify_all()
        with self.stream_cond:
            self.stream_cond.notify_all()
        if self.uav_client is not None:
            try:
                if self.dataset_recorder.state in ("arming", "recording"):
                    self.uav_client.send({"cmd": "set_record", "active": False})
                    time.sleep(0.08)
                self.uav_client.close(timeout=4.0)
            except Exception:
                pass
        try:
            self.dataset_recorder.stop()
        except Exception:
            pass
        try:
            self.registration.close()
        except Exception:
            pass
        if self.recorder is not None:
            self.recorder.close()
        rospy.signal_shutdown(reason)


def main():
    parser = argparse.ArgumentParser(description="X30 Onboard Air-Ground Joint Perception Master")
    parser.add_argument("--dog-disabled", action="store_true")
    parser.add_argument("--topic", default="/lidar_points")
    parser.add_argument("--model", choices=("pointpillars", "centerpoint"), default="pointpillars")
    parser.add_argument("--grid", choices=("256", "320"), default="320")
    parser.add_argument("--fp32", action="store_true")
    parser.add_argument("--threads", type=int, default=3)
    parser.add_argument("--pin-cpus", default="1,2,3")
    parser.add_argument("--detect-hz", type=float, default=6.0)
    parser.add_argument("--conf", type=float, default=0.30)
    parser.add_argument("--min-box-points", type=int, default=12)
    parser.add_argument("--min-hits", type=int, default=2)

    parser.add_argument("--uav-host", default="192.168.1.50")
    parser.add_argument("--uav-port", type=int, default=22)
    parser.add_argument("--uav-user", default="amov")
    parser.add_argument("--uav-key", default="/home/ysc/.ssh/p450_x30_perception_ed25519")
    parser.add_argument("--known-hosts", default="/home/ysc/.ssh/known_hosts")
    parser.add_argument("--uav-lidar-model", choices=("centerpoint", "pointpillars"), default="centerpoint")
    parser.add_argument("--uav-conf", type=float, default=0.28)
    parser.add_argument("--uav-stationary", action="store_true")

    parser.add_argument("--dog-max-points", type=int, default=32000)
    parser.add_argument("--uav-max-points", type=int, default=22000)
    parser.add_argument("--max-range-m", type=float, default=45.0)
    parser.add_argument("--no-shared-map", dest="shared_map", action="store_false", default=True)
    parser.add_argument("--stream-hz", type=float, default=10.0)
    parser.add_argument("--credits", type=int, default=2)
    parser.add_argument("--model-dir", default=str(SCRIPT_DIR / "models"))
    parser.add_argument("--record-dir", default="/home/ysc/dog_with_amov_data")
    parser.add_argument("--no-record", action="store_true")
    parser.add_argument("--standalone", action="store_true")
    args = parser.parse_args()

    if args.standalone:
        binary_stdout = None
    else:
        binary_stdout = os.fdopen(os.dup(sys.stdout.fileno()), "wb", buffering=65536)
        os.dup2(sys.stderr.fileno(), sys.stdout.fileno())

    rospy.init_node("x30_joint_perception_master", anonymous=True, disable_signals=True)
    master = X30JointPerceptionMaster(binary_stdout, args)
    for sig_name in ("SIGTERM", "SIGHUP"):
        sig = getattr(signal, sig_name, None)
        if sig is not None:
            signal.signal(sig, lambda s, _f: master.shutdown("Signal %s" % s))

    t_infer = threading.Thread(target=master.dog_inference_loop, daemon=True, name="DogInfer")
    t_coord = threading.Thread(target=master.joint_coordinator_loop, daemon=True, name="JointCoord")
    t_infer.start()
    t_coord.start()

    try:
        if args.standalone:
            rospy.spin()
        else:
            t_ctrl = threading.Thread(target=master.control_loop, daemon=True, name="JointCtrl")
            t_ctrl.start()
            master.stream_loop()
    finally:
        master.shutdown("Process exiting")
        if binary_stdout is not None:
            try:
                binary_stdout.close()
            except Exception:
                pass


if __name__ == "__main__":
    main()
