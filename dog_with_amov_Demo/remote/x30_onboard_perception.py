#!/usr/bin/env python3
"""Onboard 3D LiDAR Pedestrian Perception, Dataset Recorder & Wireless Streamer on X30 (.106).

Key design for wireless operation ("全部走无线"):
  1. 3D pedestrian detection (OpenVINO INT8 PointPillars / CenterPoint) + map_dog 3D Kalman tracking
     run 100% LOCALLY on X30 (.106) and record standardized data directly to .106's NVMe SSD
     (/home/ysc/dog_with_amov_data/sessions/<session_id>/pedestrians.jsonl & tracks_summary.csv).
  2. Wireless output uses credit=1 latest-frame overwrite and defaults to 'wireless' mode:
     - 'wireless': ROI-cropped (<=22m) ~10,000 pts/frame compressed with transposed LZ4 (~0.65 MiB/s)
       + live 10Hz tracked 3D pedestrian boxes for local RViz2 visualization over X30 Wi-Fi.
     - 'targets_only': 0 cloud bytes (<3 KB/s), pure dog pose + 3D pedestrian targets for Air-Ground fusion.
     - 'full': full cloud (for high-bandwidth diagnostics only).
"""

import argparse
import csv
from datetime import datetime
import json
import math
import os
from pathlib import Path
import sys
import threading
import time

# Force single-thread BLAS/OMP before importing numpy/openvino to protect X30 SLAM & navigation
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
import rospy
import tf2_ros
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, PointCloud2

from onboard_detector import (
    DogGroundNormalizer,
    OpenVinoCenterPointDetector,
    OpenVinoPointPillarsDetector,
    PedestrianTracker3D,
    count_points_in_boxes,
)
from wire_stream import pack_cloud_frame, pack_status
from x30_cloud_sender import extract_xyzi_and_end_ns


class LocalDatasetRecorder:
    """Asynchronous local SSD recorder writing pedestrians.jsonl and tracks_summary.csv on X30."""

    def __init__(self, base_dir: Path, model_name: str, grid_tag: str, topic: str):
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.session_id = f"x30_{ts}_{os.getpid() % 10000:04d}"
        self.session_dir = Path(base_dir) / "sessions" / self.session_id
        self.session_dir.mkdir(parents=True, exist_ok=True)

        manifest = {
            "schema_version": 1,
            "session_id": self.session_id,
            "created_at": datetime.now().isoformat(),
            "host": "x30-perception (192.168.1.106)",
            "source_topic": topic,
            "model": model_name,
            "grid": grid_tag,
            "box_convention": "flu_center_dx_yaw_v1",
            "world_frame": "map_dog",
            "local_frame": "dog_ground",
        }
        (self.session_dir / "manifest.json").write_text(
            json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8"
        )
        self._jsonl_fp = (self.session_dir / "pedestrians.jsonl").open("w", encoding="utf-8", buffering=1)
        self._track_stats = {}
        self._lock = threading.Lock()
        self.frames_recorded = 0

    def record_frame(self, record: dict):
        line = json.dumps(record, separators=(",", ":"), ensure_ascii=False, allow_nan=False)
        stamp_s = record.get("scan_end_ns", 0) * 1e-9
        with self._lock:
            self._jsonl_fp.write(line + "\n")
            self.frames_recorded += 1
            for p in record.get("pedestrians", []):
                if p.get("predicted"):
                    continue
                tid = p["track_id"]
                st = self._track_stats.get(tid)
                if st is None:
                    st = {
                        "track_id": tid,
                        "first_stamp_s": round(stamp_s, 3),
                        "last_stamp_s": round(stamp_s, 3),
                        "num_frames": 0,
                        "min_range_m": p["dog_range_m"],
                        "max_range_m": p["dog_range_m"],
                        "sum_score": 0.0,
                        "sum_speed_mps": 0.0,
                        "max_points": 0,
                    }
                    self._track_stats[tid] = st
                st["last_stamp_s"] = round(stamp_s, 3)
                st["num_frames"] += 1
                st["min_range_m"] = min(st["min_range_m"], p["dog_range_m"])
                st["max_range_m"] = max(st["max_range_m"], p["dog_range_m"])
                st["sum_score"] += p["score"]
                st["sum_speed_mps"] += p.get("speed_mps", 0.0)
                st["max_points"] = max(st["max_points"], p.get("num_points_in_box", 0))

    def flush_summary(self):
        with self._lock:
            csv_path = self.session_dir / "tracks_summary.csv"
            with csv_path.open("w", newline="", encoding="utf-8") as fp:
                writer = csv.writer(fp)
                writer.writerow(
                    [
                        "track_id",
                        "first_stamp_s",
                        "last_stamp_s",
                        "duration_s",
                        "num_frames",
                        "min_range_m",
                        "max_range_m",
                        "mean_score",
                        "mean_speed_mps",
                        "max_points_in_box",
                    ]
                )
                for tid in sorted(self._track_stats):
                    st = self._track_stats[tid]
                    n = max(1, st["num_frames"])
                    dur = max(0.0, st["last_stamp_s"] - st["first_stamp_s"])
                    writer.writerow(
                        [
                            tid,
                            st["first_stamp_s"],
                            st["last_stamp_s"],
                            round(dur, 2),
                            st["num_frames"],
                            round(st["min_range_m"], 2),
                            round(st["max_range_m"], 2),
                            round(st["sum_score"] / n, 3),
                            round(st["sum_speed_mps"] / n, 3),
                            st["max_points"],
                        ]
                    )
            try:
                self._jsonl_fp.flush()
            except Exception:
                pass

    def close(self):
        self.flush_summary()
        with self._lock:
            try:
                self._jsonl_fp.close()
            except Exception:
                pass


class X30OnboardPerceptionNode:
    def __init__(self, binary_out, args):
        self.out = binary_out
        self.out_lock = threading.Lock()
        self.args = args

        # Build detector
        model_dir = Path(args.model_dir)
        if args.model == "centerpoint":
            self.detector = OpenVinoCenterPointDetector(
                model_dir, grid_hw=320, num_threads=args.threads
            )
            grid_tag = "320x320_fp32"
        else:
            hw = (320, 168) if args.grid == "320" else (256, 136)
            self.detector = OpenVinoPointPillarsDetector(
                model_dir,
                grid_hw=hw,
                use_int8=not args.fp32,
                num_threads=args.threads,
            )
            grid_tag = f"{hw[0]}x{hw[1]}_{self.detector.precision}"
        self.model_label = f"{args.model}:{grid_tag}"

        self.normalizer = DogGroundNormalizer()
        self.tracker = PedestrianTracker3D(assoc_gate_m=1.40, max_coast_s=0.80, min_hits=args.min_hits)
        self.recorder = (
            LocalDatasetRecorder(Path(args.record_dir), args.model, grid_tag, args.topic)
            if not args.no_record
            else None
        )

        # Shared state between ROS ingest, inference worker, and wireless streamer
        self.infer_cond = threading.Condition()
        self.latest_infer_item = None

        self.stream_cond = threading.Condition()
        self.latest_stream_item = None
        self.last_acked_seq = 0
        self.sent_seq = 0
        self.dropped_stream_frames = 0

        self.det_lock = threading.Lock()
        self.latest_detections = []
        self.latest_infer_ms = 0.0
        self.latest_floor_z = -0.15
        self.latest_floor_state = "HOLD"
        self.detect_seq = 0

        self.running = True

        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(5.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.odom_lock = threading.Lock()
        self.latest_odom = None
        self.odom_sub = rospy.Subscriber("/odom", Odometry, self._on_odom, queue_size=5)
        self.cloud_sub = rospy.Subscriber(
            args.topic, PointCloud2, self._on_cloud, queue_size=1, buff_size=16 * 1024 * 1024
        )
        self.js_lock = threading.Lock()
        self.latest_joint_states = None
        self.js_sub = rospy.Subscriber("/joint_states", JointState, self._on_joint_states, queue_size=5)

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
        with self.odom_lock:
            self.latest_odom = (
                stamp_ns,
                [float(p.x), float(p.y), float(p.z)],
                [float(q.x), float(q.y), float(q.z), float(q.w)],
            )

    def _on_joint_states(self, msg: JointState):
        with self.js_lock:
            self.latest_joint_states = (list(msg.name), [round(float(v), 5) for v in msg.position])

    def _lookup_pose(self, scan_end_ns: int):
        if scan_end_ns > 0:
            t_ros = rospy.Time(scan_end_ns // 1_000_000_000, scan_end_ns % 1_000_000_000)
            try:
                tr = self.tf_buffer.lookup_transform("map", "base_link", t_ros, rospy.Duration(0.012))
                t, q = tr.transform.translation, tr.transform.rotation
                return True, "tf_exact", [float(t.x), float(t.y), float(t.z)], [float(q.x), float(q.y), float(q.z), float(q.w)]
            except Exception:
                pass
        try:
            tr = self.tf_buffer.lookup_transform("map", "base_link", rospy.Time(0))
            tf_ns = int(tr.header.stamp.to_nsec())
            if tf_ns > 0 and (scan_end_ns <= 0 or abs(tf_ns - scan_end_ns) <= 220_000_000):
                t, q = tr.transform.translation, tr.transform.rotation
                return True, "tf_latest", [float(t.x), float(t.y), float(t.z)], [float(q.x), float(q.y), float(q.z), float(q.w)]
        except Exception:
            pass
        with self.odom_lock:
            odom = self.latest_odom
        if odom is not None:
            odom_ns, xyz, quat = odom
            if scan_end_ns <= 0 or abs(odom_ns - scan_end_ns) <= 220_000_000:
                return True, "odom", xyz, quat
        return False, "none", [0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]

    def _on_cloud(self, msg: PointCloud2):
        recv_ns = time.monotonic_ns()
        try:
            xyzi, scan_end_ns = extract_xyzi_and_end_ns(msg)
        except Exception as exc:
            sys.stderr.write(f"[x30_onboard] extract error: {exc}\n")
            return
        pose_valid, pose_src, xyz, quat = self._lookup_pose(scan_end_ns)
        frame_item = (xyzi, scan_end_ns, int(msg.header.stamp.to_nsec()), recv_ns, pose_valid, pose_src, xyz, quat)

        with self.infer_cond:
            self.latest_infer_item = frame_item
            self.infer_cond.notify_all()

        with self.stream_cond:
            if self.latest_stream_item is not None:
                self.dropped_stream_frames += 1
            self.latest_stream_item = frame_item
            self.stream_cond.notify_all()

    def inference_loop(self):
        # Lower scheduling priority and optionally bind to logical CPUs 1,2,3 to protect localization_rosnode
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

        min_period_s = 1.0 / max(0.5, float(self.args.detect_hz))
        last_summary_flush = time.monotonic()

        while not rospy.is_shutdown():
            t_cycle_start = time.monotonic()
            with self.infer_cond:
                while self.running and self.latest_infer_item is None:
                    self.infer_cond.wait(timeout=0.2)
                    if rospy.is_shutdown():
                        return
                if not self.running:
                    return
                item = self.latest_infer_item
                self.latest_infer_item = None

            xyzi, scan_end_ns, header_ns, recv_ns, pose_valid, pose_src, xyz, quat = item
            t0 = time.monotonic()
            now_stamp_s = (scan_end_ns * 1e-9) if scan_end_ns > 0 else (recv_ns * 1e-9)

            ground_xyzi, r_lvl_base, floor_z, floor_state = self.normalizer.process(
                xyzi, quat if pose_valid else None, now_s=t0
            )
            if floor_state != "INVALID" and len(ground_xyzi) >= 20:
                boxes_g = self.detector.detect_ground(
                    ground_xyzi,
                    confidence=self.args.conf,
                    min_points_in_box=self.args.min_box_points,
                )
                pt_counts = count_points_in_boxes(ground_xyzi[:, :3], boxes_g) if len(boxes_g) > 0 else []
            else:
                boxes_g = np.empty((0, 8), dtype=np.float32)
                pt_counts = []

            tracked = self.tracker.update(
                boxes_g,
                pt_counts,
                now_stamp_s,
                r_lvl_base,
                floor_z,
                pose_valid,
                xyz,
                quat,
            )
            infer_ms = (time.monotonic() - t0) * 1000.0
            self.detect_seq += 1

            with self.det_lock:
                self.latest_detections = tracked
                self.latest_infer_ms = infer_ms
                self.latest_floor_z = floor_z
                self.latest_floor_state = floor_state

            if self.recorder is not None:
                rec = {
                    "schema_version": 1,
                    "session_id": self.recorder.session_id,
                    "seq": self.detect_seq,
                    "source_topic": self.args.topic,
                    "model": self.model_label,
                    "scan_end_ns": int(scan_end_ns),
                    "header_ns": int(header_ns),
                    "dog_mono_ns": int(recv_ns),
                    "pose_valid": bool(pose_valid),
                    "pose_source": pose_src,
                    "floor_state": floor_state,
                    "z_floor_level_m": round(float(floor_z), 4),
                    "T_map_from_base": {"xyz_m": [round(v, 4) for v in xyz], "quat_xyzw": [round(v, 6) for v in quat]},
                    "num_input_points": int(len(xyzi)),
                    "inference_ms": round(infer_ms, 2),
                    "pedestrians": tracked,
                }
                self.recorder.record_frame(rec)
                if time.monotonic() - last_summary_flush >= 5.0:
                    self.recorder.flush_summary()
                    last_summary_flush = time.monotonic()

            if self.detect_seq == 1 or self.detect_seq % 25 == 0:
                sys.stderr.write(
                    f"[x30_onboard] det_seq={self.detect_seq} model={self.model_label} "
                    f"infer={infer_ms:.1f}ms floor={floor_z:.3f}m({floor_state}) people={len(tracked)}\n"
                )
                sys.stderr.flush()

            # Thermal pacing to keep X30 passive-cooled i7 out of sustained thermal throttling
            elapsed = time.monotonic() - t_cycle_start
            if elapsed < min_period_s:
                time.sleep(min_period_s - elapsed)

    def _downsample_wireless_cloud(self, xyzi: np.ndarray) -> np.ndarray:
        mode = self.args.cloud_mode
        if mode == "targets_only":
            return np.empty((0, 4), dtype=np.float32)
        if mode == "full":
            return xyzi

        # 'wireless': crop within radius <= 22m & z in [-0.9, 2.5]m, cap to --wireless-points (~10,000 pts)
        if len(xyzi) == 0:
            return xyzi
        r2 = xyzi[:, 0] * xyzi[:, 0] + xyzi[:, 1] * xyzi[:, 1]
        roi = xyzi[(r2 <= 22.0 * 22.0) & (xyzi[:, 2] >= -0.95) & (xyzi[:, 2] <= 2.50)]
        cap = max(1000, int(self.args.wireless_points))
        if len(roi) > cap:
            step = max(1, len(roi) // cap)
            roi = np.ascontiguousarray(roi[::step][:cap], dtype=np.float32)
        else:
            roi = np.ascontiguousarray(roi, dtype=np.float32)
        return roi

    def stream_loop(self):
        self._write_packet(
            pack_status(
                {
                    "type": "connected",
                    "version": 2,
                    "topic": self.args.topic,
                    "cloud_mode": self.args.cloud_mode,
                    "model": self.model_label,
                    "session_id": self.recorder.session_id if self.recorder else "no_record",
                    "session_dir": str(self.recorder.session_dir) if self.recorder else "",
                    "dog_mono_ns": time.monotonic_ns(),
                    "pid": os.getpid(),
                }
            )
        )
        max_credits = max(1, int(self.args.credits))
        min_stream_period = 1.0 / max(1.0, float(self.args.stream_hz))

        while not rospy.is_shutdown():
            t_send_start = time.monotonic()
            with self.stream_cond:
                while self.running and (
                    self.latest_stream_item is None
                    or (self.sent_seq - self.last_acked_seq) >= max_credits
                ):
                    self.stream_cond.wait(timeout=0.2)
                    if rospy.is_shutdown():
                        return
                if not self.running:
                    return
                item = self.latest_stream_item
                dropped = self.dropped_stream_frames
                self.latest_stream_item = None
                self.sent_seq += 1
                seq = self.sent_seq

            xyzi, scan_end_ns, header_ns, recv_ns, pose_valid, pose_src, xyz, quat = item
            wire_pts = self._downsample_wireless_cloud(xyzi)

            with self.det_lock:
                dets = list(self.latest_detections)
                infer_ms = self.latest_infer_ms
                floor_z = self.latest_floor_z
                floor_state = self.latest_floor_state
            with self.js_lock:
                js = self.latest_joint_states
                dog_js = (list(js[0]), list(js[1])) if js else ([], [])

            meta = {
                "seq": seq,
                "source_topic": self.args.topic,
                "cloud_mode": self.args.cloud_mode,
                "model": self.model_label,
                "frame_id": "base_link",
                "num_points": int(len(wire_pts)),
                "raw_points": int(len(xyzi)),
                "header_ns": int(header_ns),
                "scan_end_ns": int(scan_end_ns),
                "recv_dog_mono_ns": int(recv_ns),
                "send_dog_mono_ns": int(time.monotonic_ns()),
                "dropped_frames": int(dropped),
                "pose_valid": bool(pose_valid),
                "pose_source": pose_src,
                "floor_z_m": round(float(floor_z), 4),
                "floor_state": floor_state,
                "onboard_infer_ms": round(float(infer_ms), 1),
                "T_map_from_base": {"xyz": xyz, "quat_xyzw": quat},
                "dog_joint_states": dog_js,
                "detections": dets,
            }
            try:
                self._write_packet(pack_cloud_frame(wire_pts, meta))
            except BrokenPipeError:
                break
            except Exception as exc:
                sys.stderr.write(f"[x30_onboard] stream pack error: {exc}\n")
                sys.stderr.flush()

            elapsed = time.monotonic() - t_send_start
            if elapsed < min_stream_period:
                time.sleep(min_stream_period - elapsed)

    def control_loop(self):
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            try:
                obj = json.loads(line)
            except Exception:
                continue
            cmd = obj.get("cmd")
            if cmd == "ack":
                ack_seq = int(obj.get("seq", 0))
                with self.stream_cond:
                    if ack_seq > self.last_acked_seq:
                        self.last_acked_seq = ack_seq
                        self.stream_cond.notify_all()
            elif cmd == "ping":
                t_recv = time.monotonic_ns()
                self._write_packet(
                    pack_status(
                        {
                            "type": "pong",
                            "token": obj.get("token"),
                            "t1_dog_mono_ns": t_recv,
                            "t2_dog_mono_ns": time.monotonic_ns(),
                        }
                    )
                )
            elif cmd == "set_mode":
                new_mode = obj.get("cloud_mode")
                if new_mode in ("wireless", "targets_only", "full"):
                    self.args.cloud_mode = new_mode
            elif cmd == "quit":
                self.shutdown("Client requested quit")
                return
        self.shutdown("Client stdin EOF")

    def shutdown(self, reason: str):
        with self.infer_cond:
            self.running = False
            self.infer_cond.notify_all()
        with self.stream_cond:
            self.running = False
            self.stream_cond.notify_all()
        if self.recorder is not None:
            self.recorder.close()
        rospy.signal_shutdown(reason)


def main():
    parser = argparse.ArgumentParser(description="X30 Onboard 3D Pedestrian Perception & Streamer")
    parser.add_argument("--topic", default="/lidar_points", help="ROS1 cloud topic (/lidar_points or /loc_body_points)")
    parser.add_argument("--model", choices=("pointpillars", "centerpoint"), default="pointpillars")
    parser.add_argument("--grid", choices=("256", "320"), default="320", help="PointPillars grid (320=±25.6m, 256=±20.5m)")
    parser.add_argument("--fp32", action="store_true", help="Force FP32 instead of INT8")
    parser.add_argument("--threads", type=int, default=3, help="OpenVINO CPU threads")
    parser.add_argument("--pin-cpus", default="1,2,3", help="Logical CPU affinity for inference worker")
    parser.add_argument("--detect-hz", type=float, default=6.0, help="Target onboard detection rate (Hz)")
    parser.add_argument("--conf", type=float, default=0.30, help="Pedestrian confidence threshold")
    parser.add_argument("--min-box-points", type=int, default=12, help="Min real LiDAR points inside detected box")
    parser.add_argument("--min-hits", type=int, default=2, help="Tracker confirmation hits")
    parser.add_argument("--cloud-mode", choices=("wireless", "targets_only", "full"), default="full")
    parser.add_argument("--wireless-points", type=int, default=10000, help="Max cloud points per frame in wireless mode")
    parser.add_argument("--stream-hz", type=float, default=10.0, help="Stream max frame rate (Hz)")
    parser.add_argument("--credits", type=int, default=2, help="Max unacked frames in flight")
    parser.add_argument("--model-dir", default=str(SCRIPT_DIR / "models"))
    parser.add_argument("--record-dir", default="/home/ysc/dog_with_amov_data")
    parser.add_argument("--no-record", action="store_true", help="Disable local SSD dataset recording")
    parser.add_argument("--standalone", action="store_true", help="Run locally on dog without SSH binary stdout")
    args = parser.parse_args()

    if args.standalone:
        binary_stdout = None
    else:
        binary_stdout = os.fdopen(os.dup(sys.stdout.fileno()), "wb", buffering=65536)
        os.dup2(sys.stderr.fileno(), sys.stdout.fileno())

    rospy.init_node("x30_onboard_perception", anonymous=True, disable_signals=True)
    node = X30OnboardPerceptionNode(binary_stdout, args)

    infer_thread = threading.Thread(target=node.inference_loop, daemon=True)
    infer_thread.start()

    try:
        if args.standalone:
            rospy.spin()
        else:
            ctrl_thread = threading.Thread(target=node.control_loop, daemon=True)
            ctrl_thread.start()
            node.stream_loop()
    finally:
        node.shutdown("Process exiting")
        if binary_stdout is not None:
            try:
                binary_stdout.close()
            except Exception:
                pass


if __name__ == "__main__":
    main()
