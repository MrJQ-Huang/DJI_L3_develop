#!/usr/bin/env python3
"""Local ROS 2 Humble wireless bridge receiving X30 onboard pedestrian detections + preview cloud.

All 3D pedestrian detection & tracking run ONBOARD X30 (.106). This local node:
  1. Connects over wireless-friendly SSH binary stream (credit=1, zero queue buildup, ~0.5-0.7 MiB/s
     in 'wireless' preview mode or <3 KB/s in 'targets_only' mode).
  2. Publishes to local ROS 2 Humble / RViz2:
     - /x30/lidar_points       (sensor_msgs/msg/PointCloud2, frame_id='base_link')
     - /x30/pedestrian_markers (visualization_msgs/msg/MarkerArray, 3D green boxes + velocity + ID)
     - /x30/pedestrians_json   (std_msgs/msg/String, structured real-time pedestrian targets for fusion)
     - /x30/dog_markers        (visualization_msgs/msg/MarkerArray, X30 body & heading)
     - /x30/odom & /tf         (map -> base_link -> lidar_link)
  3. Mirrors pedestrian detection records locally into data/sessions/<session_id>/pedestrians.jsonl.
"""

import argparse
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
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header, String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

from dog_perception.urdf_publisher import X30UrdfPublisher
from dog_perception.wire_stream import (
    CH_CLOUD,
    CH_STATUS,
    iter_packets,
    unpack_cloud_frame,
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


def yaw_to_quat(yaw: float):
    half = 0.5 * float(yaw)
    return 0.0, 0.0, math.sin(half), math.cos(half)


class X30Ros2Bridge(Node):
    def __init__(self, args):
        super().__init__("x30_ros2_bridge")
        self.args = args

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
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

        self.cloud_pub = self.create_publisher(PointCloud2, "/x30/lidar_points", sensor_qos)
        self.odom_pub = self.create_publisher(Odometry, "/x30/odom", sensor_qos)
        self.dog_marker_pub = self.create_publisher(MarkerArray, "/x30/dog_markers", sensor_qos)
        self.ped_marker_pub = self.create_publisher(MarkerArray, "/x30/pedestrian_markers", sensor_qos)
        self.ped_json_pub = self.create_publisher(String, "/x30/pedestrians_json", sensor_qos)
        self.tf_pub = self.create_publisher(TFMessage, "/tf", tf_qos)
        self.tf_static_pub = self.create_publisher(TFMessage, "/tf_static", tf_static_qos)

        self._point_fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
        ]

        self._slot_lock = threading.Lock()
        self._latest_frame = None
        self._stop_event = threading.Event()
        self._ssh_proc = None

        self._published_count = 0
        self._bytes_received = 0
        self._window_start = time.monotonic()
        self._window_frames = 0
        self._last_infer_ms = 0.0
        self._last_people_cnt = 0
        self._last_floor_z = 0.0
        self._had_markers = False

        # Local mirrored pedestrian log for immediate analysis on workstation
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        self._mirror_dir = PROJECT_ROOT / "data/sessions" / f"mirror_{ts}"
        self._mirror_dir.mkdir(parents=True, exist_ok=True)
        self._mirror_fp = (self._mirror_dir / "pedestrians_mirror.jsonl").open("w", encoding="utf-8", buffering=1)

        # Real JueYing X30 URDF + robot_state_publisher + 20Hz live/standing JointState manager
        self.urdf_pub = X30UrdfPublisher(self, PROJECT_ROOT)

        self._publish_static_tf()
        self.create_timer(2.0, self._publish_static_tf)
        self.create_timer(0.01, self._drain_latest)
        self.create_timer(5.0, self._report_stats)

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
            f"python3 -u {a.remote_script} "
            f"--topic {a.topic} "
            f"--model {a.model} "
            f"--grid {a.grid} "
            f"--detect-hz {a.detect_hz} "
            f"--conf {a.conf} "
            f"--cloud-mode {a.cloud_mode} "
            f"--wireless-points {a.wireless_points} "
            f"--stream-hz {a.stream_hz} "
            f"--credits {2 if a.cloud_mode == 'full' else 1}"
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
            self.get_logger().info(f"Connecting to X30 wireless onboard perception: {' '.join(cmd)}")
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
                                    f"X30 onboard detector connected: model={st.get('model')} "
                                    f"cloud_mode={st.get('cloud_mode')} dog_session={st.get('session_dir')}"
                                )
                        elif channel == CH_CLOUD:
                            pts, meta = unpack_cloud_frame(payload)
                            ack_line = (json.dumps({"cmd": "ack", "seq": meta["seq"]}) + "\n").encode("utf-8")
                            try:
                                proc.stdin.write(ack_line)
                                proc.stdin.flush()
                            except OSError:
                                pass
                            with self._slot_lock:
                                self._latest_frame = (pts, meta, time.monotonic())
            except Exception as exc:
                if not self._stop_event.is_set():
                    self.get_logger().warn(f"Wireless stream read error: {exc}")
            finally:
                self._terminate_proc(proc)
                self._ssh_proc = None

            if not self._stop_event.is_set():
                self.get_logger().warn("X30 wireless stream disconnected; reconnecting in 1.5s...")
                self._stop_event.wait(1.5)

    def _drain_stderr(self, pipe):
        try:
            for raw in iter(pipe.readline, b""):
                if self._stop_event.is_set():
                    break
                msg = raw.decode("utf-8", errors="replace").strip()
                if msg and "cannot load logging configuration file" not in msg:
                    self.get_logger().info(f"[x30-dog] {msg}")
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
            proc.wait(timeout=1.5)
        except Exception:
            try:
                proc.kill()
            except Exception:
                pass

    def _drain_latest(self):
        with self._slot_lock:
            item = self._latest_frame
            self._latest_frame = None
        if item is None:
            return

        points_xyzi, meta, _ = item
        stamp = self.get_clock().now().to_msg()

        pose_info = meta.get("T_map_from_base") or {}
        xyz = pose_info.get("xyz") or [0.0, 0.0, 0.0]
        quat = pose_info.get("quat_xyzw") or [0.0, 0.0, 0.0, 1.0]
        q_norm = math.sqrt(sum(float(v) * float(v) for v in quat))
        quat = [0.0, 0.0, 0.0, 1.0] if (q_norm < 1e-6 or not math.isfinite(q_norm)) else [float(v) / q_norm for v in quat]

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = "map"
        tf_msg.child_frame_id = "base_link"
        tf_msg.transform.translation.x = float(xyz[0])
        tf_msg.transform.translation.y = float(xyz[1])
        tf_msg.transform.translation.z = float(xyz[2])
        tf_msg.transform.rotation.x = quat[0]
        tf_msg.transform.rotation.y = quat[1]
        tf_msg.transform.rotation.z = quat[2]
        tf_msg.transform.rotation.w = quat[3]
        self.tf_pub.publish(TFMessage(transforms=[tf_msg]))

        if meta.get("pose_valid"):
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = "map"
            odom.child_frame_id = "base_link"
            odom.pose.pose.position.x = float(xyz[0])
            odom.pose.pose.position.y = float(xyz[1])
            odom.pose.pose.position.z = float(xyz[2])
            odom.pose.pose.orientation = tf_msg.transform.rotation
            self.odom_pub.publish(odom)

        if len(points_xyzi) > 0:
            cloud = PointCloud2()
            cloud.header = Header(stamp=stamp, frame_id="base_link")
            n_pts = int(points_xyzi.shape[0])
            cloud.height = 1
            cloud.width = n_pts
            cloud.fields = self._point_fields
            cloud.is_bigendian = False
            cloud.point_step = 16
            cloud.row_step = n_pts * 16
            cloud.is_dense = True
            cloud.data = np.ascontiguousarray(points_xyzi, dtype="<f4").tobytes()
            self.cloud_pub.publish(cloud)

        dets = meta.get("detections") or []
        self._last_infer_ms = float(meta.get("onboard_infer_ms", 0.0))
        self._last_people_cnt = len(dets)
        self._last_floor_z = float(meta.get("floor_z_m", 0.0))

        self.urdf_pub.update_live_joints(meta.get("dog_joint_states"), stamp=stamp)
        self.dog_marker_pub.publish(self._make_dog_markers(stamp, meta))
        self.ped_marker_pub.publish(self._make_pedestrian_markers(stamp, dets))

        # Publish lightweight object-level JSON message & mirror to local disk
        target_packet = {
            "seq": meta.get("seq"),
            "scan_end_ns": meta.get("scan_end_ns"),
            "model": meta.get("model"),
            "onboard_infer_ms": self._last_infer_ms,
            "floor_z_m": self._last_floor_z,
            "pose_valid": meta.get("pose_valid"),
            "T_map_from_base": pose_info,
            "pedestrians": dets,
        }
        json_str = json.dumps(target_packet, separators=(",", ":"), ensure_ascii=False)
        self.ped_json_pub.publish(String(data=json_str))
        try:
            self._mirror_fp.write(json_str + "\n")
        except Exception:
            pass

        self._published_count += 1
        self._window_frames += 1

    def _make_dog_markers(self, stamp, meta: dict) -> MarkerArray:
        """Non-occluding heading arrow ahead of the real X30 URDF nose + status HUD."""
        arr = MarkerArray()

        # Clear any legacy procedural cube body id=1
        del_cube = Marker()
        del_cube.header.stamp = stamp
        del_cube.header.frame_id = "base_link"
        del_cube.ns = "x30_ego"
        del_cube.id = 1
        del_cube.action = Marker.DELETE
        arr.markers.append(del_cube)

        # Forward heading arrow starting in front of the X30 URDF snout (+0.52m -> +1.28m)
        arrow = Marker()
        arrow.header.stamp = stamp
        arrow.header.frame_id = "base_link"
        arrow.ns = "x30_ego"
        arrow.id = 2
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD
        arrow.pose.orientation.w = 1.0
        arrow.points.append(Point(x=0.52, y=0.0, z=0.02))
        arrow.points.append(Point(x=1.28, y=0.0, z=0.02))
        arrow.scale.x = 0.055
        arrow.scale.y = 0.13
        arrow.scale.z = 0.18
        arrow.color.r = 0.05
        arrow.color.g = 0.96
        arrow.color.b = 0.72
        arrow.color.a = 0.95
        arrow.lifetime = Duration(sec=1, nanosec=0)
        arr.markers.append(arrow)

        label = Marker()
        label.header.stamp = stamp
        label.header.frame_id = "base_link"
        label.ns = "x30_ego"
        label.id = 3
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.z = 0.45
        label.pose.orientation.w = 1.0
        label.scale.z = 0.18
        label.color.r = 0.85
        label.color.g = 0.95
        label.color.b = 1.0
        label.color.a = 0.95
        n_ped = len(meta.get("detections") or [])
        label.text = f"绝影 X30 [Onboard {meta.get('model','PP')} {meta.get('onboard_infer_ms',0):.0f}ms | People: {n_ped}]"
        label.lifetime = Duration(sec=1, nanosec=0)
        arr.markers.append(label)
        return arr

    def _make_pedestrian_markers(self, stamp, detections: list) -> MarkerArray:
        arr = MarkerArray()
        if not detections:
            if self._had_markers:
                clr = Marker()
                clr.header.stamp = stamp
                clr.header.frame_id = "base_link"
                clr.action = Marker.DELETEALL
                arr.markers.append(clr)
                self._had_markers = False
            return arr

        # Clear previous frame IDs cleanly before adding active detections so disappeared tracks vanish instantly
        clr = Marker()
        clr.header.stamp = stamp
        clr.header.frame_id = "base_link"
        clr.action = Marker.DELETEALL
        arr.markers.append(clr)
        self._had_markers = True

        lifetime = Duration(sec=0, nanosec=450_000_000)

        for idx, det in enumerate(detections):
            frame_id = det.get("frame_id", "base_link")
            box = det.get("box") or [0, 0, 0, 0.68, 0.65, 1.72, 0.0]
            cx, cy, cz, dx, dy, dz, yaw = (float(v) for v in box[:7])
            score = float(det.get("score", 0.0))
            track_id = int(det.get("track_id", idx + 1))
            dist = float(det.get("dog_range_m", math.hypot(cx, cy)))
            speed = float(det.get("speed_mps", 0.0))
            qx, qy, qz, qw = yaw_to_quat(yaw)

            cube = Marker()
            cube.header.stamp = stamp
            cube.header.frame_id = frame_id
            cube.ns = "ped_fill"
            cube.id = track_id
            cube.type = Marker.CUBE
            cube.action = Marker.ADD
            cube.pose.position.x = cx
            cube.pose.position.y = cy
            cube.pose.position.z = cz
            cube.pose.orientation.x = qx
            cube.pose.orientation.y = qy
            cube.pose.orientation.z = qz
            cube.pose.orientation.w = qw
            cube.scale.x = max(0.25, dx)
            cube.scale.y = max(0.25, dy)
            cube.scale.z = max(0.40, dz)
            cube.color.r = 0.10
            cube.color.g = 0.95
            cube.color.b = 0.40
            cube.color.a = 0.24
            cube.lifetime = lifetime
            arr.markers.append(cube)

            wire = Marker()
            wire.header.stamp = stamp
            wire.header.frame_id = frame_id
            wire.ns = "ped_wire"
            wire.id = track_id
            wire.type = Marker.LINE_LIST
            wire.action = Marker.ADD
            wire.pose.orientation.w = 1.0
            wire.scale.x = 0.035
            wire.color.r = 0.20
            wire.color.g = 1.0
            wire.color.b = 0.45
            wire.color.a = 0.98
            wire.lifetime = lifetime
            c_yaw, s_yaw = math.cos(yaw), math.sin(yaw)
            rot = np.array([[c_yaw, -s_yaw, 0.0], [s_yaw, c_yaw, 0.0], [0.0, 0.0, 1.0]], dtype=np.float32)
            corners = (BOX_SIGNS * np.array([dx, dy, dz], dtype=np.float32)) @ rot.T + np.array([cx, cy, cz], dtype=np.float32)
            for a_i, b_i in BOX_EDGES:
                pa, pb = corners[a_i], corners[b_i]
                wire.points.append(Point(x=float(pa[0]), y=float(pa[1]), z=float(pa[2])))
                wire.points.append(Point(x=float(pb[0]), y=float(pb[1]), z=float(pb[2])))
            arr.markers.append(wire)

            txt = Marker()
            txt.header.stamp = stamp
            txt.header.frame_id = frame_id
            txt.ns = "ped_label"
            txt.id = track_id
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = cx
            txt.pose.position.y = cy
            txt.pose.position.z = cz + 0.5 * dz + 0.22
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.22
            txt.color.r = 1.0
            txt.color.g = 0.95
            txt.color.b = 0.25
            txt.color.a = 1.0
            txt.text = f"Person #{track_id} | {score:.2f} | {dist:.1f}m | {speed:.1f}m/s"
            txt.lifetime = lifetime
            arr.markers.append(txt)

        return arr

    def _report_stats(self):
        now = time.monotonic()
        dt = max(1e-3, now - self._window_start)
        hz = self._window_frames / dt
        mbps = (self._bytes_received / (1024 * 1024)) / dt
        self.get_logger().info(
            f"Stream={hz:.1f} Hz | link_bw={mbps:.2f} MiB/s | "
            f"dog_infer={self._last_infer_ms:.1f} ms | floor={self._last_floor_z:.2f} m | people={self._last_people_cnt}"
        )
        self._window_start = now
        self._window_frames = 0
        self._bytes_received = 0

    def close(self):
        self._stop_event.set()
        self._terminate_proc(self._ssh_proc)
        self.urdf_pub.close()
        try:
            self._mirror_fp.close()
        except Exception:
            pass


def main():
    parser = argparse.ArgumentParser(description="X30 Onboard Perception -> ROS 2 Humble RViz2 Bridge")
    parser.add_argument("--host", default="x30-perception", help="SSH host alias or user@ip")
    parser.add_argument(
        "--remote-script",
        default="/home/ysc/dog_with_amov_bridge/x30_onboard_perception.py",
        help="Path to x30_onboard_perception.py on X30",
    )
    parser.add_argument("--topic", default="/lidar_points", help="X30 ROS1 cloud topic (/lidar_points full 80k wired default)")
    parser.add_argument("--model", choices=("pointpillars", "centerpoint"), default="pointpillars")
    parser.add_argument("--grid", choices=("256", "320"), default="320")
    parser.add_argument("--detect-hz", type=float, default=6.0)
    parser.add_argument("--conf", type=float, default=0.30)
    parser.add_argument("--cloud-mode", choices=("wireless", "targets_only", "full"), default="full")
    parser.add_argument("--wireless-points", type=int, default=10000)
    parser.add_argument("--stream-hz", type=float, default=10.0)
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = X30Ros2Bridge(args)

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
