#!/usr/bin/env python3
"""Local ROS 2 Humble bridge for X30 + AMOV Onboard Joint Air-Ground Point Cloud, Pose & Trajectory.

All 3D detection, BBS3D+ICP global registration, and multi-target fusion run ONBOARD X30 (.106),
which wirelessly pulls AMOV P450 (.50) over X30021369_5G Wi-Fi.
This node receives synchronized unified-frame (dog_cloud, amov_cloud, poses, trails, fused_targets)
from X30 (.106) and publishes to ROS 2 Humble / RViz2:
  - /x30/lidar_points                (PointCloud2, frame_id='map', Dog live 360-deg cloud)
  - /amov/lidar_points               (PointCloud2, frame_id='map', AMOV registered live cloud)
  - /x30/pose                        (PoseStamped, frame_id='map', Dog 3D position & attitude)
  - /amov/pose                       (PoseStamped, frame_id='map', AMOV 3D position & attitude)
  - /x30/trajectory                  (Path, frame_id='map', Dog persistent outdoor motion trajectory)
  - /amov/trajectory                 (Path, frame_id='map', AMOV persistent outdoor 3D flight trajectory)
  - /air_ground/platform_markers     (MarkerArray, 3D articulated X30 dog, AMOV quadrotor, attitude & HUD)
  - /air_ground/trajectory_markers   (MarkerArray, 3D trajectory ribbons, waypoints & UAV altitude curtains)
  - /air_ground/fused_target_markers (MarkerArray, CO_OBSERVED / DOG / UAV 3D boxes & badges)
  - /air_ground/joint_state_json     (String, structured real-time joint fusion output)
  - /tf & /tf_static                 (map -> base_link -> lidar_link, map -> amov_base_link)
"""

import argparse
from collections import deque
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from nav_msgs.msg import Path as RosPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import ColorRGBA, Header, String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

from dog_perception.wire_stream import (
    CH_JOINT,
    CH_STATUS,
    iter_packets,
    unpack_joint_frame,
    unpack_status,
)

BOX_SIGNS = np.array(
    [
        (-0.5, -0.5, -0.5),
        (0.5, -0.5, -0.5),
        (0.5, 0.5, -0.5),
        (-0.5, 0.5, -0.5),
        (-0.5, -0.5, 0.5),
        (0.5, -0.5, 0.5),
        (0.5, 0.5, 0.5),
        (-0.5, 0.5, 0.5),
    ],
    dtype=np.float32,
)
BOX_EDGES = (
    (0, 1), (1, 2), (2, 3), (3, 0),
    (4, 5), (5, 6), (6, 7), (7, 4),
    (0, 4), (1, 5), (2, 6), (3, 7),
)

ROLE_STYLE = {
    "CO_OBSERVED": ((0.18, 0.92, 0.62), "DOG+UAV 共视"),
    "VEHICLE_ONLY": ((0.18, 0.68, 1.00), "DOG 狗端"),
    "UAV_BLIND_SPOT": ((1.00, 0.58, 0.17), "UAV 无人机"),
}

UNIT_CIRCLE_24 = np.array(
    [(math.cos(2.0 * math.pi * i / 24), math.sin(2.0 * math.pi * i / 24), 0.0) for i in range(25)],
    dtype=np.float32,
)


def yaw_to_quat(yaw: float):
    half = 0.5 * float(yaw)
    return 0.0, 0.0, math.sin(half), math.cos(half)


def norm_quat(quat):
    q = [float(v) for v in (quat or (0.0, 0.0, 0.0, 1.0))]
    n = math.sqrt(sum(v * v for v in q))
    if n < 1e-6 or not math.isfinite(n):
        return [0.0, 0.0, 0.0, 1.0]
    return [v / n for v in q]


def quat_to_rot(quat) -> np.ndarray:
    x, y, z, w = norm_quat(quat)
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=np.float32,
    )


def quat_to_rpy_deg(quat):
    x, y, z, w = norm_quat(quat)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))

    sinp = 2.0 * (w * y - z * x)
    pitch = math.degrees(math.copysign(math.pi / 2, sinp)) if abs(sinp) >= 1.0 else math.degrees(math.asin(sinp))

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.degrees(math.atan2(siny_cosp, cosy_cosp))
    return round(roll, 1), round(pitch, 1), round(yaw, 1)


def make_pose_stamped(stamp, frame_id: str, xyz, quat) -> PoseStamped:
    ps = PoseStamped()
    ps.header = Header(stamp=stamp, frame_id=frame_id)
    ps.pose.position.x = float(xyz[0])
    ps.pose.position.y = float(xyz[1])
    ps.pose.position.z = float(xyz[2])
    q = norm_quat(quat)
    ps.pose.orientation.x = q[0]
    ps.pose.orientation.y = q[1]
    ps.pose.orientation.z = q[2]
    ps.pose.orientation.w = q[3]
    return ps


class X30JointRos2Bridge(Node):
    def __init__(self, args):
        super().__init__("x30_joint_ros2_bridge")
        self.args = args

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        marker_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=4,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        tf_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        tf_static_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.dog_cloud_pub = self.create_publisher(PointCloud2, "/x30/lidar_points", sensor_qos)
        self.uav_cloud_pub = self.create_publisher(PointCloud2, "/amov/lidar_points", sensor_qos)
        self.dog_pose_pub = self.create_publisher(PoseStamped, "/x30/pose", sensor_qos)
        self.uav_pose_pub = self.create_publisher(PoseStamped, "/amov/pose", sensor_qos)
        self.dog_path_pub = self.create_publisher(RosPath, "/x30/trajectory", sensor_qos)
        self.uav_path_pub = self.create_publisher(RosPath, "/amov/trajectory", sensor_qos)
        self.platform_pub = self.create_publisher(MarkerArray, "/air_ground/platform_markers", marker_qos)
        self.traj_marker_pub = self.create_publisher(MarkerArray, "/air_ground/trajectory_markers", marker_qos)
        self.target_pub = self.create_publisher(MarkerArray, "/air_ground/fused_target_markers", marker_qos)
        self.state_pub = self.create_publisher(String, "/air_ground/joint_state_json", sensor_qos)
        self.tf_pub = self.create_publisher(TFMessage, "/tf", tf_qos)
        self.tf_static_pub = self.create_publisher(TFMessage, "/tf_static", tf_static_qos)

        self._point_fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
        ]

        self._slot_lock = threading.Lock()
        self._latest_joint = None
        self._stop_event = threading.Event()
        self._ssh_proc = None
        self._had_target_markers = False

        # Persistent outdoor trajectory buffers (up to 4,000 poses ~ 160m+ outdoor experiment path)
        self._dog_poses = deque(maxlen=4000)
        self._dog_pts = deque(maxlen=4000)
        self._dog_mileage_m = 0.0

        self._uav_poses = deque(maxlen=4000)
        self._uav_pts = deque(maxlen=4000)
        self._uav_mileage_m = 0.0
        self._prev_reg_locked = False

        self._bytes_received = 0
        self._window_start = time.monotonic()
        self._window_frames = 0
        self._last_meta = {}

        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        self._mirror_dir = PROJECT_ROOT / "data/joint_sessions" / f"mirror_{ts}"
        self._mirror_dir.mkdir(parents=True, exist_ok=True)
        self._mirror_fp = (self._mirror_dir / "joint_targets_mirror.jsonl").open("w", encoding="utf-8", buffering=1)

        self._publish_static_tf()
        self.create_timer(2.0, self._publish_static_tf)
        self.create_timer(0.01, self._drain_latest)
        self.create_timer(4.0, self._report_stats)

        self._reader_thread = threading.Thread(target=self._ssh_stream_loop, daemon=True)
        self._reader_thread.start()

    def _publish_static_tf(self):
        now = self.get_clock().now().to_msg()
        st = TransformStamped()
        st.header.stamp = now
        st.header.frame_id = "base_link"
        st.child_frame_id = "lidar_link"
        st.transform.rotation.w = 1.0
        self.tf_static_pub.publish(TFMessage(transforms=[st]))

    def _build_ssh_cmd(self):
        a = self.args
        remote_cmd = (
            f"source /opt/ros/noetic/setup.bash && "
            f"python3 -u {a.remote_script} "
            f"--topic {a.topic} "
            f"--model {a.model} "
            f"--grid {a.grid} "
            f"--detect-hz {a.detect_hz} "
            f"--conf {a.conf} "
            f"--uav-host {a.uav_host} "
            f"--uav-lidar-model {a.uav_lidar_model} "
            f"--dog-max-points {a.dog_max_points} "
            f"--uav-max-points {a.uav_max_points} "
            f"--stream-hz {a.stream_hz} "
            f"--credits 2"
        )
        return [
            "ssh",
            "-T",
            "-o", "BatchMode=yes",
            "-o", "Compression=no",
            "-o", "IPQoS=lowdelay",
            "-o", "ServerAliveInterval=5",
            "-o", "ServerAliveCountMax=2",
            a.host,
            remote_cmd,
        ]

    def _ssh_stream_loop(self):
        while not self._stop_event.is_set():
            cmd = self._build_ssh_cmd()
            self.get_logger().info(f"Connecting to X30 Joint Perception Master: {self.args.host} -> AMOV {self.args.uav_host}")
            try:
                proc = subprocess.Popen(
                    cmd,
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    bufsize=0,
                )
                self._ssh_proc = proc
            except Exception as exc:
                self.get_logger().error(f"Failed to spawn SSH: {exc}")
                self._stop_event.wait(1.5)
                continue

            threading.Thread(target=self._drain_stderr, args=(proc.stderr,), daemon=True).start()
            buf = bytearray()
            try:
                while not self._stop_event.is_set():
                    chunk = proc.stdout.read(65536)
                    if not chunk:
                        break
                    self._bytes_received += len(chunk)
                    buf.extend(chunk)
                    for channel, payload in iter_packets(buf):
                        if channel == CH_STATUS:
                            st = unpack_status(payload)
                            if st.get("type") == "connected":
                                self.get_logger().info(
                                    f"X30 Joint Master online: master={st.get('master_host')} "
                                    f"uav={st.get('uav_host')} dog_model={st.get('dog_model')} "
                                    f"session={st.get('session_dir')}"
                                )
                        elif channel == CH_JOINT:
                            dog_pts, uav_pts, meta = unpack_joint_frame(payload)
                            ack = (json.dumps({"cmd": "ack", "seq": meta["seq"]}) + "\n").encode("utf-8")
                            try:
                                proc.stdin.write(ack)
                                proc.stdin.flush()
                            except OSError:
                                pass
                            with self._slot_lock:
                                self._latest_joint = (dog_pts, uav_pts, meta)
            except Exception as exc:
                if not self._stop_event.is_set():
                    self.get_logger().warn(f"Joint stream error: {exc}")
            finally:
                self._terminate_proc(proc)
                self._ssh_proc = None

            if not self._stop_event.is_set():
                self.get_logger().warn("Joint stream disconnected; reconnecting in 1.5s...")
                self._stop_event.wait(1.5)

    def _drain_stderr(self, pipe):
        try:
            for raw in iter(pipe.readline, b""):
                if self._stop_event.is_set():
                    break
                msg = raw.decode("utf-8", errors="replace").strip()
                if msg and "cannot load logging configuration file" not in msg:
                    self.get_logger().info(f"[x30-master] {msg}")
        except Exception:
            pass

    @staticmethod
    def _terminate_proc(proc):
        if proc is None:
            return
        try:
            if proc.stdin:
                proc.stdin.write(b'{"cmd":"quit"}\n')
                proc.stdin.flush()
        except Exception:
            pass
        try:
            proc.terminate()
            proc.wait(timeout=2.0)
        except Exception:
            try:
                proc.kill()
            except Exception:
                pass

    def _make_cloud_msg(self, stamp, frame_id: str, xyzi: np.ndarray) -> PointCloud2:
        cloud = PointCloud2()
        cloud.header = Header(stamp=stamp, frame_id=frame_id)
        n_pts = int(xyzi.shape[0])
        cloud.height = 1
        cloud.width = n_pts
        cloud.fields = self._point_fields
        cloud.is_bigendian = False
        cloud.point_step = 16
        cloud.row_step = n_pts * 16
        cloud.is_dense = True
        cloud.data = np.ascontiguousarray(xyzi, dtype="<f4").tobytes() if n_pts > 0 else b""
        return cloud

    def _update_trajectories(self, stamp, meta: dict, d_xyz, d_quat, uav_pose):
        # 1. Dog trajectory
        if not self._dog_pts:
            seed_trail = meta.get("dog_trail") or []
            for pt in seed_trail[:-1]:
                self._dog_pts.append((float(pt[0]), float(pt[1]), float(pt[2])))
                self._dog_poses.append(make_pose_stamped(stamp, "map", pt, d_quat))
            self._dog_pts.append((float(d_xyz[0]), float(d_xyz[1]), float(d_xyz[2])))
            self._dog_poses.append(make_pose_stamped(stamp, "map", d_xyz, d_quat))
        else:
            step_d = math.dist(self._dog_pts[-1], d_xyz)
            if step_d >= 0.04:
                if step_d <= 5.0:
                    self._dog_mileage_m += step_d
                self._dog_pts.append((float(d_xyz[0]), float(d_xyz[1]), float(d_xyz[2])))
                self._dog_poses.append(make_pose_stamped(stamp, "map", d_xyz, d_quat))

        if "distance_m" in (meta.get("dog_pose_world") or {}):
            self._dog_mileage_m = max(self._dog_mileage_m, float(meta["dog_pose_world"]["distance_m"]))

        dog_path = RosPath()
        dog_path.header = Header(stamp=stamp, frame_id="map")
        dog_path.poses = list(self._dog_poses)
        if len(dog_path.poses) == 1:
            # Duplicate stationary start pose by 1mm so RViz2 Path display initializes cleanly immediately
            p_eps = make_pose_stamped(stamp, "map", [d_xyz[0] + 0.001, d_xyz[1], d_xyz[2]], d_quat)
            dog_path.poses.append(p_eps)
        self.dog_path_pub.publish(dog_path)

        # 2. UAV trajectory (reset cleanly if registration unlocked/relocalized)
        is_locked = meta.get("registration_state") == "LOCKED" and uav_pose is not None
        if not is_locked:
            if self._prev_reg_locked:
                self._uav_poses.clear()
                self._uav_pts.clear()
                self._uav_mileage_m = 0.0
            self._prev_reg_locked = False
            return

        self._prev_reg_locked = True
        u_xyz = [float(v) for v in uav_pose["xyz"]]
        u_quat = norm_quat(uav_pose.get("quat_xyzw"))
        if not self._uav_pts:
            seed_u = meta.get("uav_trail") or []
            for pt in seed_u[:-1]:
                self._uav_pts.append((float(pt[0]), float(pt[1]), float(pt[2])))
                self._uav_poses.append(make_pose_stamped(stamp, "map", pt, u_quat))
            self._uav_pts.append((u_xyz[0], u_xyz[1], u_xyz[2]))
            self._uav_poses.append(make_pose_stamped(stamp, "map", u_xyz, u_quat))
        else:
            step_u = math.dist(self._uav_pts[-1], u_xyz)
            if step_u >= 0.04:
                if step_u <= 5.0:
                    self._uav_mileage_m += step_u
                self._uav_pts.append((u_xyz[0], u_xyz[1], u_xyz[2]))
                self._uav_poses.append(make_pose_stamped(stamp, "map", u_xyz, u_quat))

        if "distance_m" in uav_pose:
            self._uav_mileage_m = max(self._uav_mileage_m, float(uav_pose["distance_m"]))

        uav_path = RosPath()
        uav_path.header = Header(stamp=stamp, frame_id="map")
        uav_path.poses = list(self._uav_poses)
        if len(uav_path.poses) == 1:
            p_eps = make_pose_stamped(stamp, "map", [u_xyz[0] + 0.001, u_xyz[1], u_xyz[2]], u_quat)
            uav_path.poses.append(p_eps)
        self.uav_path_pub.publish(uav_path)

    def _drain_latest(self):
        with self._slot_lock:
            item = self._latest_joint
            self._latest_joint = None
        if item is None:
            return

        dog_pts, uav_pts, meta = item
        self._last_meta = meta
        stamp = self.get_clock().now().to_msg()

        # 1. Dog & UAV Poses + TF
        tfs = []
        dog_pose = meta.get("dog_pose_world") or {}
        d_xyz = [float(v) for v in (dog_pose.get("xyz") or [0.0, 0.0, 0.35])]
        d_quat = norm_quat(dog_pose.get("quat_xyzw"))

        self.dog_pose_pub.publish(make_pose_stamped(stamp, "map", d_xyz, d_quat))

        tf_dog = TransformStamped()
        tf_dog.header = Header(stamp=stamp, frame_id="map")
        tf_dog.child_frame_id = "base_link"
        tf_dog.transform.translation.x, tf_dog.transform.translation.y, tf_dog.transform.translation.z = d_xyz
        tf_dog.transform.rotation.x, tf_dog.transform.rotation.y, tf_dog.transform.rotation.z, tf_dog.transform.rotation.w = d_quat
        tfs.append(tf_dog)

        uav_pose = meta.get("uav_pose_world")
        if uav_pose:
            u_xyz = [float(v) for v in (uav_pose.get("xyz") or [0.0, 0.0, 1.0])]
            u_quat = norm_quat(uav_pose.get("quat_xyzw"))
            self.uav_pose_pub.publish(make_pose_stamped(stamp, "map", u_xyz, u_quat))

            tf_uav = TransformStamped()
            tf_uav.header = Header(stamp=stamp, frame_id="map")
            tf_uav.child_frame_id = "amov_base_link"
            tf_uav.transform.translation.x, tf_uav.transform.translation.y, tf_uav.transform.translation.z = u_xyz
            tf_uav.transform.rotation.x, tf_uav.transform.rotation.y, tf_uav.transform.rotation.z, tf_uav.transform.rotation.w = u_quat
            tfs.append(tf_uav)

        self.tf_pub.publish(TFMessage(transforms=tfs))

        # 2. Update & publish persistent trajectories (/x30/trajectory, /amov/trajectory, /air_ground/trajectory_markers)
        self._update_trajectories(stamp, meta, d_xyz, d_quat, uav_pose)
        self.traj_marker_pub.publish(self._make_trajectory_markers(stamp))

        # 3. Publish Dog & AMOV PointCloud2 in unified 'map' frame
        if len(dog_pts) > 0:
            self.dog_cloud_pub.publish(self._make_cloud_msg(stamp, "map", dog_pts))
        if len(uav_pts) > 0 or meta.get("registration_state") == "LOCKED":
            self.uav_cloud_pub.publish(self._make_cloud_msg(stamp, "map", uav_pts))

        # 4. Publish Articulated 3D Dog & Quadrotor Pose/Attitude Models + Fused Targets
        self.platform_pub.publish(self._make_platform_markers(stamp, meta, d_xyz, d_quat))
        self.target_pub.publish(self._make_target_markers(stamp, meta.get("fused_targets") or []))

        json_str = json.dumps(meta, separators=(",", ":"), ensure_ascii=False)
        self.state_pub.publish(String(data=json_str))
        if meta.get("fused_targets") or meta.get("seq", 0) % 10 == 1:
            try:
                self._mirror_fp.write(json_str + "\n")
            except Exception:
                pass

        self._window_frames += 1

    @staticmethod
    def _append_axes_triad(arr: MarkerArray, stamp, ns: str, base_id: int, origin_xyz, rot: np.ndarray, axis_len: float, width: float, life: Duration):
        """Draw RGB (+X Red, +Y Green, +Z Blue) 3D body attitude triad."""
        triad = Marker()
        triad.header = Header(stamp=stamp, frame_id="map")
        triad.ns = ns
        triad.id = base_id
        triad.type = Marker.LINE_LIST
        triad.action = Marker.ADD
        triad.pose.orientation.w = 1.0
        triad.scale.x = width
        triad.lifetime = life

        o = np.asarray(origin_xyz, dtype=np.float32)
        axes = [
            (np.array([axis_len, 0.0, 0.0], dtype=np.float32), ColorRGBA(r=1.0, g=0.22, b=0.22, a=1.0)),
            (np.array([0.0, axis_len, 0.0], dtype=np.float32), ColorRGBA(r=0.20, g=1.0, b=0.35, a=1.0)),
            (np.array([0.0, 0.0, axis_len], dtype=np.float32), ColorRGBA(r=0.28, g=0.58, b=1.0, a=1.0)),
        ]
        for vec_local, col in axes:
            tip = o + rot @ vec_local
            triad.points.append(Point(x=float(o[0]), y=float(o[1]), z=float(o[2])))
            triad.points.append(Point(x=float(tip[0]), y=float(tip[1]), z=float(tip[2])))
            triad.colors.append(col)
            triad.colors.append(col)
        arr.markers.append(triad)

    def _make_platform_markers(self, stamp, meta: dict, d_xyz, d_quat) -> MarkerArray:
        arr = MarkerArray()
        life = Duration(sec=1, nanosec=0)

        # =====================================================================
        # 1. Articulated 3D JueYing X30 Robot Dog Pose & Attitude Visualization
        # =====================================================================
        d_pos = np.asarray(d_xyz, dtype=np.float32)
        d_rot = quat_to_rot(d_quat)
        d_rpy = (meta.get("dog_pose_world") or {}).get("rpy_deg") or quat_to_rpy_deg(d_quat)

        # 1a. X30 main torso chassis
        dog_torso = Marker()
        dog_torso.header = Header(stamp=stamp, frame_id="map")
        dog_torso.ns = "x30_dog_model"
        dog_torso.id = 1
        dog_torso.type = Marker.CUBE
        dog_torso.action = Marker.ADD
        dog_torso.pose.position.x, dog_torso.pose.position.y, dog_torso.pose.position.z = float(d_pos[0]), float(d_pos[1]), float(d_pos[2])
        dog_torso.pose.orientation.x, dog_torso.pose.orientation.y, dog_torso.pose.orientation.z, dog_torso.pose.orientation.w = d_quat
        dog_torso.scale.x, dog_torso.scale.y, dog_torso.scale.z = 0.72, 0.34, 0.20
        dog_torso.color = ColorRGBA(r=0.10, g=0.78, b=1.0, a=0.88)
        dog_torso.lifetime = life
        arr.markers.append(dog_torso)

        # 1b. X30 forward head/snout module (unmistakable nose direction!)
        head_pos = d_pos + d_rot @ np.array([0.38, 0.0, 0.07], dtype=np.float32)
        dog_head = Marker()
        dog_head.header = Header(stamp=stamp, frame_id="map")
        dog_head.ns = "x30_dog_model"
        dog_head.id = 2
        dog_head.type = Marker.CUBE
        dog_head.action = Marker.ADD
        dog_head.pose.position.x, dog_head.pose.position.y, dog_head.pose.position.z = float(head_pos[0]), float(head_pos[1]), float(head_pos[2])
        dog_head.pose.orientation.x, dog_head.pose.orientation.y, dog_head.pose.orientation.z, dog_head.pose.orientation.w = d_quat
        dog_head.scale.x, dog_head.scale.y, dog_head.scale.z = 0.20, 0.22, 0.15
        dog_head.color = ColorRGBA(r=0.18, g=0.98, b=0.72, a=0.95)
        dog_head.lifetime = life
        arr.markers.append(dog_head)

        # 1c. X30 4 legs + wireframe outline
        dog_legs = Marker()
        dog_legs.header = Header(stamp=stamp, frame_id="map")
        dog_legs.ns = "x30_dog_model"
        dog_legs.id = 3
        dog_legs.type = Marker.LINE_LIST
        dog_legs.action = Marker.ADD
        dog_legs.pose.orientation.w = 1.0
        dog_legs.scale.x = 0.045
        dog_legs.color = ColorRGBA(r=0.22, g=0.88, b=1.0, a=0.95)
        dog_legs.lifetime = life
        leg_z_drop = max(0.12, float(d_pos[2]))
        for lx, ly in ((0.27, 0.15), (0.27, -0.15), (-0.27, 0.15), (-0.27, -0.15)):
            hip = d_pos + d_rot @ np.array([lx, ly, -0.06], dtype=np.float32)
            foot = np.array([hip[0], hip[1], max(0.0, float(d_pos[2]) - leg_z_drop)], dtype=np.float32)
            dog_legs.points.append(Point(x=float(hip[0]), y=float(hip[1]), z=float(hip[2])))
            dog_legs.points.append(Point(x=float(foot[0]), y=float(foot[1]), z=float(foot[2])))
        arr.markers.append(dog_legs)

        # 1d. Bold X30 Heading Arrow (1.15m forward)
        dog_arrow = Marker()
        dog_arrow.header = Header(stamp=stamp, frame_id="map")
        dog_arrow.ns = "x30_dog_model"
        dog_arrow.id = 4
        dog_arrow.type = Marker.ARROW
        dog_arrow.action = Marker.ADD
        arrow_tip = d_pos + d_rot @ np.array([1.15, 0.0, 0.0], dtype=np.float32)
        dog_arrow.points.append(Point(x=float(d_pos[0]), y=float(d_pos[1]), z=float(d_pos[2]) + 0.12))
        dog_arrow.points.append(Point(x=float(arrow_tip[0]), y=float(arrow_tip[1]), z=float(arrow_tip[2]) + 0.12))
        dog_arrow.scale.x = 0.065  # shaft diameter
        dog_arrow.scale.y = 0.14   # head diameter
        dog_arrow.scale.z = 0.20   # head length
        dog_arrow.color = ColorRGBA(r=0.10, g=1.0, b=0.78, a=1.0)
        dog_arrow.lifetime = life
        arr.markers.append(dog_arrow)

        # 1e. X30 Ground Footprint Ring + 3D Attitude Axes Triad
        dog_ring = Marker()
        dog_ring.header = Header(stamp=stamp, frame_id="map")
        dog_ring.ns = "x30_dog_model"
        dog_ring.id = 5
        dog_ring.type = Marker.LINE_STRIP
        dog_ring.action = Marker.ADD
        dog_ring.pose.orientation.w = 1.0
        dog_ring.scale.x = 0.03
        dog_ring.color = ColorRGBA(r=0.18, g=0.85, b=1.0, a=0.90)
        dog_ring.lifetime = life
        for cpt in UNIT_CIRCLE_24 * 0.58:
            dog_ring.points.append(Point(x=float(d_pos[0] + cpt[0]), y=float(d_pos[1] + cpt[1]), z=0.015))
        arr.markers.append(dog_ring)

        self._append_axes_triad(arr, stamp, "x30_attitude_axes", 6, d_pos + np.array([0.0, 0.0, 0.16], dtype=np.float32), d_rot, 0.55, 0.035, life)

        dog_txt = Marker()
        dog_txt.header = Header(stamp=stamp, frame_id="map")
        dog_txt.ns = "x30_dog_model"
        dog_txt.id = 7
        dog_txt.type = Marker.TEXT_VIEW_FACING
        dog_txt.action = Marker.ADD
        dog_txt.pose.position.x = float(d_pos[0])
        dog_txt.pose.position.y = float(d_pos[1])
        dog_txt.pose.position.z = float(d_pos[2]) + 0.58
        dog_txt.pose.orientation.w = 1.0
        dog_txt.scale.z = 0.19
        dog_txt.color = ColorRGBA(r=0.40, g=0.95, b=1.0, a=1.0)
        dog_txt.text = (
            f"绝影 X30 主控 | Pos({d_pos[0]:+.2f}, {d_pos[1]:+.2f}, {d_pos[2]:+.2f}m)\n"
            f"Yaw {d_rpy[2]:+.1f}° Pitch {d_rpy[1]:+.1f}° Roll {d_rpy[0]:+.1f}° | 里程 {self._dog_mileage_m:.2f}m"
        )
        dog_txt.lifetime = life
        arr.markers.append(dog_txt)

        # =====================================================================
        # 2. Articulated 3D AMOV P450 Quadrotor Pose, Attitude & Altitude Model
        # =====================================================================
        uav_pose = meta.get("uav_pose_world")
        if uav_pose:
            u_pos = np.asarray(uav_pose["xyz"], dtype=np.float32)
            u_quat = norm_quat(uav_pose.get("quat_xyzw"))
            u_rot = quat_to_rot(u_quat)
            u_rpy = uav_pose.get("rpy_deg") or quat_to_rpy_deg(u_quat)

            # 2a. Central avionics hub
            uav_hub = Marker()
            uav_hub.header = Header(stamp=stamp, frame_id="map")
            uav_hub.ns = "amov_uav_model"
            uav_hub.id = 20
            uav_hub.type = Marker.CUBE
            uav_hub.action = Marker.ADD
            uav_hub.pose.position.x, uav_hub.pose.position.y, uav_hub.pose.position.z = float(u_pos[0]), float(u_pos[1]), float(u_pos[2])
            uav_hub.pose.orientation.x, uav_hub.pose.orientation.y, uav_hub.pose.orientation.z, uav_hub.pose.orientation.w = u_quat
            uav_hub.scale.x, uav_hub.scale.y, uav_hub.scale.z = 0.24, 0.18, 0.11
            uav_hub.color = ColorRGBA(r=1.0, g=0.62, b=0.12, a=0.95)
            uav_hub.lifetime = life
            arr.markers.append(uav_hub)

            # 2b. X-frame 4 diagonal carbon arms + 4 rotor rings (front 2 green, rear 2 orange)
            arm_len = 0.26
            rotor_r = 0.14
            arms_mk = Marker()
            arms_mk.header = Header(stamp=stamp, frame_id="map")
            arms_mk.ns = "amov_uav_model"
            arms_mk.id = 21
            arms_mk.type = Marker.LINE_LIST
            arms_mk.action = Marker.ADD
            arms_mk.pose.orientation.w = 1.0
            arms_mk.scale.x = 0.032
            arms_mk.color = ColorRGBA(r=0.95, g=0.82, b=0.45, a=0.98)
            arms_mk.lifetime = life

            rotors_mk = Marker()
            rotors_mk.header = Header(stamp=stamp, frame_id="map")
            rotors_mk.ns = "amov_uav_model"
            rotors_mk.id = 22
            rotors_mk.type = Marker.LINE_LIST
            rotors_mk.action = Marker.ADD
            rotors_mk.pose.orientation.w = 1.0
            rotors_mk.scale.x = 0.026
            rotors_mk.lifetime = life

            for sx, sy in ((1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)):
                motor_local = np.array([sx * arm_len, sy * arm_len, 0.03], dtype=np.float32)
                motor_w = u_pos + u_rot @ motor_local
                arms_mk.points.append(Point(x=float(u_pos[0]), y=float(u_pos[1]), z=float(u_pos[2])))
                arms_mk.points.append(Point(x=float(motor_w[0]), y=float(motor_w[1]), z=float(motor_w[2])))

                r_col = (
                    ColorRGBA(r=0.18, g=1.0, b=0.55, a=1.0)
                    if sx > 0
                    else ColorRGBA(r=1.0, g=0.52, b=0.12, a=1.0)
                )
                ring_w = (UNIT_CIRCLE_24 * rotor_r) @ u_rot.T + motor_w
                for idx_c in range(len(ring_w) - 1):
                    p0, p1 = ring_w[idx_c], ring_w[idx_c + 1]
                    rotors_mk.points.append(Point(x=float(p0[0]), y=float(p0[1]), z=float(p0[2])))
                    rotors_mk.points.append(Point(x=float(p1[0]), y=float(p1[1]), z=float(p1[2])))
                    rotors_mk.colors.append(r_col)
                    rotors_mk.colors.append(r_col)

            arr.markers.append(arms_mk)
            arr.markers.append(rotors_mk)

            # 2c. Bold AMOV Nose Heading Arrow (1.15m forward along UAV +X)
            uav_arrow = Marker()
            uav_arrow.header = Header(stamp=stamp, frame_id="map")
            uav_arrow.ns = "amov_uav_model"
            uav_arrow.id = 23
            uav_arrow.type = Marker.ARROW
            uav_arrow.action = Marker.ADD
            u_tip = u_pos + u_rot @ np.array([1.15, 0.0, 0.0], dtype=np.float32)
            uav_arrow.points.append(Point(x=float(u_pos[0]), y=float(u_pos[1]), z=float(u_pos[2])))
            uav_arrow.points.append(Point(x=float(u_tip[0]), y=float(u_tip[1]), z=float(u_tip[2])))
            uav_arrow.scale.x = 0.06
            uav_arrow.scale.y = 0.14
            uav_arrow.scale.z = 0.20
            uav_arrow.color = ColorRGBA(r=1.0, g=0.78, b=0.15, a=1.0)
            uav_arrow.lifetime = life
            arr.markers.append(uav_arrow)

            # 2d. UAV 3D Attitude Axes Triad (+X Red, +Y Green, +Z Blue)
            self._append_axes_triad(arr, stamp, "amov_attitude_axes", 24, u_pos, u_rot, 0.55, 0.035, life)

            # 2e. Vertical Altitude Drop-Line + Ground Shadow Ring (crucial for 3D outdoor flight awareness!)
            drop = Marker()
            drop.header = Header(stamp=stamp, frame_id="map")
            drop.ns = "amov_uav_model"
            drop.id = 25
            drop.type = Marker.LINE_LIST
            drop.action = Marker.ADD
            drop.pose.orientation.w = 1.0
            drop.scale.x = 0.022
            drop.color = ColorRGBA(r=1.0, g=0.68, b=0.22, a=0.75)
            drop.lifetime = life
            # Vertical line + ground crosshair
            drop.points.append(Point(x=float(u_pos[0]), y=float(u_pos[1]), z=float(u_pos[2])))
            drop.points.append(Point(x=float(u_pos[0]), y=float(u_pos[1]), z=0.015))
            drop.points.append(Point(x=float(u_pos[0] - 0.25), y=float(u_pos[1]), z=0.015))
            drop.points.append(Point(x=float(u_pos[0] + 0.25), y=float(u_pos[1]), z=0.015))
            drop.points.append(Point(x=float(u_pos[0]), y=float(u_pos[1] - 0.25), z=0.015))
            drop.points.append(Point(x=float(u_pos[0]), y=float(u_pos[1] + 0.25), z=0.015))
            arr.markers.append(drop)

            shadow = Marker()
            shadow.header = Header(stamp=stamp, frame_id="map")
            shadow.ns = "amov_uav_model"
            shadow.id = 26
            shadow.type = Marker.LINE_STRIP
            shadow.action = Marker.ADD
            shadow.pose.orientation.w = 1.0
            shadow.scale.x = 0.028
            shadow.color = ColorRGBA(r=1.0, g=0.62, b=0.16, a=0.88)
            shadow.lifetime = life
            for cpt in UNIT_CIRCLE_24 * 0.42:
                shadow.points.append(Point(x=float(u_pos[0] + cpt[0]), y=float(u_pos[1] + cpt[1]), z=0.015))
            arr.markers.append(shadow)

            # 2f. UAV Pose & Attitude Label
            uav_txt = Marker()
            uav_txt.header = Header(stamp=stamp, frame_id="map")
            uav_txt.ns = "amov_uav_model"
            uav_txt.id = 27
            uav_txt.type = Marker.TEXT_VIEW_FACING
            uav_txt.action = Marker.ADD
            uav_txt.pose.position.x, uav_txt.pose.position.y, uav_txt.pose.position.z = float(u_pos[0]), float(u_pos[1]), float(u_pos[2]) + 0.48
            uav_txt.pose.orientation.w = 1.0
            uav_txt.scale.z = 0.19
            uav_txt.color = ColorRGBA(r=1.0, g=0.78, b=0.28, a=1.0)
            rtt = meta.get("uav_rtt_ms")
            rtt_s = f"RTT {rtt:.1f}ms" if rtt is not None else "Wi-Fi"
            uav_txt.text = (
                f"AMOV P450 ({rtt_s}) | Pos({u_pos[0]:+.2f}, {u_pos[1]:+.2f}, H={u_pos[2]:.2f}m)\n"
                f"Yaw {u_rpy[2]:+.1f}° Pitch {u_rpy[1]:+.1f}° Roll {u_rpy[0]:+.1f}° | 航程 {self._uav_mileage_m:.2f}m"
            )
            uav_txt.lifetime = life
            arr.markers.append(uav_txt)

        # =====================================================================
        # 3. Top Floating Joint Registration & Telemetry HUD Banner
        # =====================================================================
        hud = Marker()
        hud.header = Header(stamp=stamp, frame_id="map")
        hud.ns = "joint_hud"
        hud.id = 100
        hud.type = Marker.TEXT_VIEW_FACING
        hud.action = Marker.ADD
        hud.pose.position.x = float(d_pos[0])
        hud.pose.position.y = float(d_pos[1])
        hud.pose.position.z = 2.45
        hud.pose.orientation.w = 1.0
        hud.scale.z = 0.23
        reg_state = meta.get("registration_state", "WAITING")
        aln = meta.get("alignment")
        n_tgt = len(meta.get("fused_targets") or [])
        if reg_state == "LOCKED" and aln:
            hud.color = ColorRGBA(r=0.22, g=0.96, b=0.62, a=1.0)
            hud.text = (
                f"[空地联合点云已锁定 LOCKED] 残差 {aln.get('residual_cm', 0):.1f}cm · "
                f"内点 {aln.get('inlier_ratio', 0)*100:.0f}% | "
                f"X30: {meta.get('dog_wire_points', 0)}点 ({self._dog_mileage_m:.1f}m) + "
                f"AMOV: {meta.get('uav_wire_points', 0)}点 ({self._uav_mileage_m:.1f}m) | "
                f"融合目标: {n_tgt}"
            )
        else:
            hud.color = ColorRGBA(r=1.0, g=0.82, b=0.28, a=1.0)
            hud.text = (
                f"[空地自动配准中: {reg_state}] AMOV={meta.get('uav_state')} "
                f"(子图 {meta.get('uav_submap_frames', 0)} 帧 / 搜索第 {meta.get('search_attempts', 0)} 轮) | "
                f"X30: {meta.get('dog_wire_points', 0)}点"
            )
        hud.lifetime = life
        arr.markers.append(hud)
        return arr

    def _make_trajectory_markers(self, stamp) -> MarkerArray:
        """Build 3D trajectory ribbons, waypoint spheres, and UAV 3D altitude curtain lines."""
        arr = MarkerArray()
        life = Duration(sec=1, nanosec=500_000_000)

        # 1. Dog Trajectory Ribbon + Waypoint Spheres
        if len(self._dog_pts) >= 2:
            d_line = Marker()
            d_line.header = Header(stamp=stamp, frame_id="map")
            d_line.ns = "x30_trajectory"
            d_line.id = 1
            d_line.type = Marker.LINE_STRIP
            d_line.action = Marker.ADD
            d_line.pose.orientation.w = 1.0
            d_line.scale.x = 0.055
            d_line.color = ColorRGBA(r=0.08, g=0.86, b=1.0, a=0.95)
            d_line.lifetime = life
            for pt in self._dog_pts:
                d_line.points.append(Point(x=pt[0], y=pt[1], z=pt[2]))
            arr.markers.append(d_line)

        if self._dog_pts:
            d_wp = Marker()
            d_wp.header = Header(stamp=stamp, frame_id="map")
            d_wp.ns = "x30_trajectory"
            d_wp.id = 2
            d_wp.type = Marker.SPHERE_LIST
            d_wp.action = Marker.ADD
            d_wp.pose.orientation.w = 1.0
            d_wp.scale.x = d_wp.scale.y = d_wp.scale.z = 0.09
            d_wp.color = ColorRGBA(r=0.20, g=0.98, b=0.82, a=0.95)
            d_wp.lifetime = life
            last_wp = None
            for pt in self._dog_pts:
                if last_wp is None or math.dist(last_wp, pt) >= 0.40:
                    d_wp.points.append(Point(x=pt[0], y=pt[1], z=pt[2]))
                    last_wp = pt
            arr.markers.append(d_wp)

        # 2. AMOV UAV 3D Flight Trajectory Ribbon + Waypoints + Altitude Curtain Drop-Ticks
        if len(self._uav_pts) >= 2:
            u_line = Marker()
            u_line.header = Header(stamp=stamp, frame_id="map")
            u_line.ns = "amov_trajectory"
            u_line.id = 10
            u_line.type = Marker.LINE_STRIP
            u_line.action = Marker.ADD
            u_line.pose.orientation.w = 1.0
            u_line.scale.x = 0.055
            u_line.color = ColorRGBA(r=1.0, g=0.62, b=0.14, a=0.96)
            u_line.lifetime = life
            for pt in self._uav_pts:
                u_line.points.append(Point(x=pt[0], y=pt[1], z=pt[2]))
            arr.markers.append(u_line)

        if self._uav_pts:
            u_wp = Marker()
            u_wp.header = Header(stamp=stamp, frame_id="map")
            u_wp.ns = "amov_trajectory"
            u_wp.id = 11
            u_wp.type = Marker.SPHERE_LIST
            u_wp.action = Marker.ADD
            u_wp.pose.orientation.w = 1.0
            u_wp.scale.x = u_wp.scale.y = u_wp.scale.z = 0.095
            u_wp.color = ColorRGBA(r=1.0, g=0.82, b=0.22, a=0.96)
            u_wp.lifetime = life

            curtain = Marker()
            curtain.header = Header(stamp=stamp, frame_id="map")
            curtain.ns = "amov_trajectory"
            curtain.id = 12
            curtain.type = Marker.LINE_LIST
            curtain.action = Marker.ADD
            curtain.pose.orientation.w = 1.0
            curtain.scale.x = 0.016
            curtain.color = ColorRGBA(r=1.0, g=0.62, b=0.18, a=0.45)
            curtain.lifetime = life

            last_wp = None
            last_curtain = None
            for pt in self._uav_pts:
                if last_wp is None or math.dist(last_wp, pt) >= 0.40:
                    u_wp.points.append(Point(x=pt[0], y=pt[1], z=pt[2]))
                    last_wp = pt
                if last_curtain is None or math.dist(last_curtain, pt) >= 0.80:
                    curtain.points.append(Point(x=pt[0], y=pt[1], z=pt[2]))
                    curtain.points.append(Point(x=pt[0], y=pt[1], z=0.015))
                    last_curtain = pt
            arr.markers.append(u_wp)
            if curtain.points:
                arr.markers.append(curtain)

        return arr

    def _make_target_markers(self, stamp, targets: list) -> MarkerArray:
        arr = MarkerArray()
        if not targets:
            if self._had_target_markers:
                clr = Marker()
                clr.header = Header(stamp=stamp, frame_id="map")
                clr.action = Marker.DELETEALL
                arr.markers.append(clr)
                self._had_target_markers = False
            return arr

        clr = Marker()
        clr.header = Header(stamp=stamp, frame_id="map")
        clr.action = Marker.DELETEALL
        arr.markers.append(clr)
        self._had_target_markers = True

        life = Duration(sec=0, nanosec=450_000_000)
        for idx, tgt in enumerate(targets):
            box = tgt.get("box_world") or [0, 0, 0.85, 0.68, 0.65, 1.72, 0.0]
            cx, cy, cz, dx, dy, dz, yaw = (float(v) for v in box[:7])
            tid = int(tgt.get("id", idx + 1))
            role = tgt.get("role", "VEHICLE_ONLY")
            (cr, cg, cb), role_tag = ROLE_STYLE.get(role, ((0.2, 0.9, 0.5), role))
            conf = float(tgt.get("confidence", 0.0))
            dist = float(tgt.get("distance_m", math.hypot(cx, cy)))
            qx, qy, qz, qw = yaw_to_quat(yaw)

            cube = Marker()
            cube.header = Header(stamp=stamp, frame_id="map")
            cube.ns = "fused_fill"
            cube.id = tid
            cube.type = Marker.CUBE
            cube.action = Marker.ADD
            cube.pose.position.x, cube.pose.position.y, cube.pose.position.z = cx, cy, cz
            cube.pose.orientation.x, cube.pose.orientation.y, cube.pose.orientation.z, cube.pose.orientation.w = qx, qy, qz, qw
            cube.scale.x, cube.scale.y, cube.scale.z = max(0.28, dx), max(0.28, dy), max(0.45, dz)
            cube.color = ColorRGBA(r=cr, g=cg, b=cb, a=0.22)
            cube.lifetime = life
            arr.markers.append(cube)

            wire = Marker()
            wire.header = Header(stamp=stamp, frame_id="map")
            wire.ns = "fused_wire"
            wire.id = tid
            wire.type = Marker.LINE_LIST
            wire.action = Marker.ADD
            wire.pose.orientation.w = 1.0
            wire.scale.x = 0.042 if role == "CO_OBSERVED" else 0.032
            wire.color = ColorRGBA(r=cr, g=cg, b=cb, a=0.98)
            wire.lifetime = life
            c_yaw, s_yaw = math.cos(yaw), math.sin(yaw)
            rot = np.array([[c_yaw, -s_yaw, 0.0], [s_yaw, c_yaw, 0.0], [0.0, 0.0, 1.0]], dtype=np.float32)
            corners = (BOX_SIGNS * np.array([dx, dy, dz], dtype=np.float32)) @ rot.T + np.array([cx, cy, cz], dtype=np.float32)
            for a_i, b_i in BOX_EDGES:
                pa, pb = corners[a_i], corners[b_i]
                wire.points.append(Point(x=float(pa[0]), y=float(pa[1]), z=float(pa[2])))
                wire.points.append(Point(x=float(pb[0]), y=float(pb[1]), z=float(pb[2])))
            arr.markers.append(wire)

            txt = Marker()
            txt.header = Header(stamp=stamp, frame_id="map")
            txt.ns = "fused_label"
            txt.id = tid
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = cx, cy, cz + 0.5 * dz + 0.24
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.21
            txt.color = ColorRGBA(r=cr, g=cg, b=cb, a=1.0)
            txt.text = f"[{role_tag}] #{tid} | {conf:.2f} | {dist:.1f}m"
            txt.lifetime = life
            arr.markers.append(txt)

        return arr

    def _report_stats(self):
        now = time.monotonic()
        dt = max(1e-3, now - self._window_start)
        hz = self._window_frames / dt
        mbps = (self._bytes_received / (1024 * 1024)) / dt
        m = self._last_meta
        aln = m.get("alignment") or {}
        res_s = f"{aln.get('residual_cm')}cm" if aln else "-"
        self.get_logger().info(
            f"Joint={hz:.1f}Hz ({mbps:.2f}MiB/s) | reg={m.get('registration_state','-')}({res_s}) | "
            f"dog={m.get('dog_wire_points',0)}pts({len(self._dog_pts)}wp,{self._dog_mileage_m:.2f}m) "
            f"uav={m.get('uav_wire_points',0)}pts({len(self._uav_pts)}wp,{self._uav_mileage_m:.2f}m,rtt={m.get('uav_rtt_ms')}ms) | "
            f"fused_targets={len(m.get('fused_targets') or [])}"
        )
        self._window_start = now
        self._window_frames = 0
        self._bytes_received = 0

    def close(self):
        self._stop_event.set()
        self._terminate_proc(self._ssh_proc)
        try:
            self._mirror_fp.close()
        except Exception:
            pass


def main():
    parser = argparse.ArgumentParser(description="X30 + AMOV Joint Air-Ground Perception -> ROS 2 RViz2 Bridge")
    parser.add_argument("--host", default="x30-perception")
    parser.add_argument("--remote-script", default="/home/ysc/dog_with_amov_bridge/x30_joint_perception.py")
    parser.add_argument("--topic", default="/lidar_points")
    parser.add_argument("--model", choices=("pointpillars", "centerpoint"), default="pointpillars")
    parser.add_argument("--grid", choices=("256", "320"), default="320")
    parser.add_argument("--detect-hz", type=float, default=6.0)
    parser.add_argument("--conf", type=float, default=0.30)
    parser.add_argument("--uav-host", default="192.168.1.50")
    parser.add_argument("--uav-lidar-model", choices=("centerpoint", "pointpillars"), default="centerpoint")
    parser.add_argument("--dog-max-points", type=int, default=42000)
    parser.add_argument("--uav-max-points", type=int, default=22000)
    parser.add_argument("--stream-hz", type=float, default=10.0)
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = X30JointRos2Bridge(args)

    def _handle_sig(*_):
        node.close()
        os._exit(0)

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
