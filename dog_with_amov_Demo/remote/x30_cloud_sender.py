#!/usr/bin/env python3
"""Read-only ROS 1 Noetic point cloud + SLAM TF sender running on X30 (x30-perception .106).

Streams compressed XYZI clouds + map->base_link TF pose over private stdout using X30E framing,
with latest-frame overwrite and credit-based backpressure so stale frames never queue up.
"""

import argparse
import json
import os
import sys
import threading
import time

# Ensure ROS 1 Noetic Python packages are importable even via non-interactive SSH
if "/opt/ros/noetic/lib/python3/dist-packages" not in sys.path:
    sys.path.insert(0, "/opt/ros/noetic/lib/python3/dist-packages")

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import numpy as np
import rospy
import tf2_ros
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2

from wire_stream import pack_cloud_frame, pack_status

FLOAT32_DATATYPE = 7
FLOAT64_DATATYPE = 8


def extract_xyzit_and_end_ns(msg: PointCloud2):
    """Zero-copy strided extraction of finite little-endian (N, 5) [x, y, z, intensity, offset_time_s],
    plus (scan_base_ns, scan_end_ns). Preserves per-point relative timestamps for offline LIO deskewing.
    """
    header_ns = int(msg.header.stamp.to_nsec())
    n_total = int(msg.width) * int(msg.height)
    if n_total <= 0 or not msg.data:
        return np.empty((0, 5), dtype=np.float32), header_ns, header_ns

    field_map = {f.name: f for f in msg.fields}
    for req in ("x", "y", "z"):
        if req not in field_map or field_map[req].datatype != FLOAT32_DATATYPE:
            raise ValueError(f"PointCloud2 missing float32 field {req!r}")

    endian = ">" if msg.is_bigendian else "<"
    names = ["x", "y", "z"]
    formats = [f"{endian}f4"] * 3
    offsets = [field_map["x"].offset, field_map["y"].offset, field_map["z"].offset]

    has_intensity = "intensity" in field_map and field_map["intensity"].datatype == FLOAT32_DATATYPE
    if has_intensity:
        names.append("intensity")
        formats.append(f"{endian}f4")
        offsets.append(field_map["intensity"].offset)

    has_ts = "timestamp" in field_map and field_map["timestamp"].datatype == FLOAT64_DATATYPE
    if has_ts:
        names.append("timestamp")
        formats.append(f"{endian}f8")
        offsets.append(field_map["timestamp"].offset)

    dtype = np.dtype({"names": names, "formats": formats, "offsets": offsets, "itemsize": msg.point_step})
    arr = np.ndarray(
        shape=(msg.height, msg.width),
        dtype=dtype,
        buffer=msg.data,
        strides=(msg.row_step, msg.point_step),
    ).reshape(-1)

    x = arr["x"]
    y = arr["y"]
    z = arr["z"]
    inten = arr["intensity"] if has_intensity else np.zeros_like(x)
    xyzi = np.column_stack((x, y, z, inten)).astype(np.float32, copy=False)

    finite_mask = np.isfinite(xyzi).all(axis=1)
    xyzi_valid = xyzi[finite_mask]
    n_valid = len(xyzi_valid)
    xyzit = np.empty((n_valid, 5), dtype=np.float32)
    xyzit[:, :4] = xyzi_valid
    xyzit[:, 4] = 0.0

    scan_base_ns = header_ns
    scan_end_ns = header_ns
    if has_ts and n_valid > 0:
        valid_ts = np.asarray(arr["timestamp"][finite_mask], dtype=np.float64)
        ts_ok = np.isfinite(valid_ts) & (valid_ts > 0.0)
        if np.any(ts_ok):
            min_ts = float(np.min(valid_ts[ts_ok]))
            max_ts = float(np.max(valid_ts[ts_ok]))
            # Livox MID-360 point timestamp in msg_MID360 is milliseconds (timestamp / 1000 == seconds)
            cand_base_ns = int(round(min_ts * 1e6))
            cand_end_ns = int(round(max_ts * 1e6))
            if header_ns == 0 or abs(cand_end_ns - header_ns) < int(2e9):
                scan_base_ns = cand_base_ns
                scan_end_ns = cand_end_ns
            rel_s = np.where(ts_ok, (valid_ts - min_ts) * 1e-3, 0.0)
            xyzit[:, 4] = np.clip(rel_s, 0.0, 2.0).astype(np.float32)

    return xyzit, scan_base_ns, scan_end_ns


def extract_xyzi_and_end_ns(msg: PointCloud2):
    """Zero-copy strided extraction of finite little-endian XYZI points and scan_end_ns."""
    xyzit, _, scan_end_ns = extract_xyzit_and_end_ns(msg)
    return np.ascontiguousarray(xyzit[:, :4], dtype=np.float32), scan_end_ns


class CloudSender:
    def __init__(self, binary_out, topic: str, max_credits: int = 2, max_points: int = 0):
        self.out = binary_out
        self.out_lock = threading.Lock()
        self.topic = topic
        self.max_credits = max(1, int(max_credits))
        self.max_points = int(max_points)

        self.cond = threading.Condition()
        self.latest_msg = None
        self.latest_recv_mono_ns = 0
        self.last_acked_seq = 0
        self.sent_seq = 0
        self.dropped_frames = 0
        self.running = True

        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(5.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.odom_lock = threading.Lock()
        self.latest_odom = None
        self.odom_sub = rospy.Subscriber("/odom", Odometry, self._on_odom, queue_size=5)
        self.cloud_sub = rospy.Subscriber(
            self.topic, PointCloud2, self._on_cloud, queue_size=1, buff_size=16 * 1024 * 1024
        )

    def _write_packet(self, data: bytes):
        with self.out_lock:
            self.out.write(data)
            self.out.flush()

    def _on_odom(self, msg: Odometry):
        stamp_ns = int(msg.header.stamp.to_nsec())
        if stamp_ns <= 0:
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        with self.odom_lock:
            self.latest_odom = (
                stamp_ns,
                [float(p.x), float(p.y), float(p.z)],
                [float(q.x), float(q.y), float(q.z), float(q.w)],
            )

    def _on_cloud(self, msg: PointCloud2):
        now_ns = time.monotonic_ns()
        with self.cond:
            if self.latest_msg is not None:
                self.dropped_frames += 1
            self.latest_msg = msg
            self.latest_recv_mono_ns = now_ns
            self.cond.notify_all()

    def _lookup_pose(self, scan_end_ns: int):
        """Lookup map -> base_link at scan_end_ns; fallback to latest TF within 150ms or /odom."""
        if scan_end_ns > 0:
            target_time = rospy.Time(scan_end_ns // 1_000_000_000, scan_end_ns % 1_000_000_000)
            try:
                tr = self.tf_buffer.lookup_transform("map", "base_link", target_time, rospy.Duration(0.015))
                t = tr.transform.translation
                q = tr.transform.rotation
                return True, "tf_exact", [float(t.x), float(t.y), float(t.z)], [float(q.x), float(q.y), float(q.z), float(q.w)]
            except Exception:
                pass

        try:
            tr = self.tf_buffer.lookup_transform("map", "base_link", rospy.Time(0))
            tf_ns = int(tr.header.stamp.to_nsec())
            if tf_ns > 0 and (scan_end_ns <= 0 or abs(tf_ns - scan_end_ns) <= 200_000_000):
                t = tr.transform.translation
                q = tr.transform.rotation
                return True, "tf_latest", [float(t.x), float(t.y), float(t.z)], [float(q.x), float(q.y), float(q.z), float(q.w)]
        except Exception:
            pass

        with self.odom_lock:
            odom = self.latest_odom
        if odom is not None:
            odom_ns, xyz, quat = odom
            if scan_end_ns <= 0 or abs(odom_ns - scan_end_ns) <= 200_000_000:
                return True, "odom", xyz, quat

        return False, "none", [0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]

    def control_loop(self):
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            try:
                cmd_obj = json.loads(line)
            except Exception:
                continue
            cmd = cmd_obj.get("cmd")
            if cmd == "ack":
                ack_seq = int(cmd_obj.get("seq", 0))
                with self.cond:
                    if ack_seq > self.last_acked_seq:
                        self.last_acked_seq = ack_seq
                        self.cond.notify_all()
            elif cmd == "ping":
                t_recv = time.monotonic_ns()
                self._write_packet(
                    pack_status(
                        {
                            "type": "pong",
                            "token": cmd_obj.get("token"),
                            "t1_dog_mono_ns": t_recv,
                            "t2_dog_mono_ns": time.monotonic_ns(),
                        }
                    )
                )
            elif cmd == "quit":
                with self.cond:
                    self.running = False
                    self.cond.notify_all()
                rospy.signal_shutdown("Client requested quit")
                break
        # EOF on stdin -> terminate cleanly
        with self.cond:
            self.running = False
            self.cond.notify_all()
        rospy.signal_shutdown("Client stdin EOF")

    def send_loop(self):
        self._write_packet(
            pack_status(
                {
                    "type": "connected",
                    "version": 1,
                    "topic": self.topic,
                    "dog_mono_ns": time.monotonic_ns(),
                    "pid": os.getpid(),
                }
            )
        )
        while not rospy.is_shutdown():
            with self.cond:
                while self.running and (
                    self.latest_msg is None or (self.sent_seq - self.last_acked_seq) >= self.max_credits
                ):
                    self.cond.wait(timeout=0.2)
                    if rospy.is_shutdown():
                        return
                if not self.running:
                    return
                msg = self.latest_msg
                recv_mono_ns = self.latest_recv_mono_ns
                dropped = self.dropped_frames
                self.latest_msg = None
                self.sent_seq += 1
                seq = self.sent_seq

            t0 = time.monotonic_ns()
            try:
                xyzi, scan_end_ns = extract_xyzi_and_end_ns(msg)
                if self.max_points > 0 and len(xyzi) > self.max_points:
                    step = max(1, len(xyzi) // self.max_points)
                    xyzi = np.ascontiguousarray(xyzi[::step][: self.max_points])
                pose_valid, pose_src, xyz, quat = self._lookup_pose(scan_end_ns)
                meta = {
                    "seq": seq,
                    "source_topic": self.topic,
                    "frame_id": "base_link",
                    "orig_frame_id": msg.header.frame_id,
                    "num_points": int(len(xyzi)),
                    "header_ns": int(msg.header.stamp.to_nsec()),
                    "scan_end_ns": int(scan_end_ns),
                    "recv_dog_mono_ns": int(recv_mono_ns),
                    "send_dog_mono_ns": int(time.monotonic_ns()),
                    "encode_prep_ms": round((time.monotonic_ns() - t0) / 1e6, 2),
                    "dropped_frames": int(dropped),
                    "pose_valid": bool(pose_valid),
                    "pose_source": pose_src,
                    "T_map_from_base": {"xyz": xyz, "quat_xyzw": quat},
                    "detections": [],
                }
                pkt = pack_cloud_frame(xyzi, meta)
                self._write_packet(pkt)
            except BrokenPipeError:
                break
            except Exception as exc:
                sys.stderr.write(f"[x30_cloud_sender] frame error: {exc}\n")
                sys.stderr.flush()


def main():
    # Reserve private stdout solely for X30E binary packets; redirect print/ROS stdout to stderr
    binary_stdout = os.fdopen(os.dup(sys.stdout.fileno()), "wb", buffering=65536)
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())

    parser = argparse.ArgumentParser(description="X30 ROS1 PointCloud2 + TF binary streamer")
    parser.add_argument("--topic", default="/lidar_points", help="PointCloud2 topic (/lidar_points or /loc_body_points)")
    parser.add_argument("--credits", type=int, default=2, help="Max unacknowledged frames in flight")
    parser.add_argument("--max-points", type=int, default=0, help="Optional point cap (0 = full resolution)")
    args = parser.parse_args()

    rospy.init_node("x30_cloud_sender", anonymous=True, disable_signals=True)
    sender = CloudSender(binary_stdout, topic=args.topic, max_credits=args.credits, max_points=args.max_points)

    ctrl_thread = threading.Thread(target=sender.control_loop, daemon=True)
    ctrl_thread.start()
    try:
        sender.send_loop()
    finally:
        try:
            binary_stdout.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
