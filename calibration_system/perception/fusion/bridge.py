"""ROS-only child process: python -m ...fusion.bridge --help.

Publishes complete frames to bounded history or the supervisor's framed stream.
"""
import argparse
import errno
import os
from pathlib import Path
import time
import struct
import sys
import tempfile
import uuid

import numpy as np

from ..calibration import load_session
from .engine import CloudFrame
from .inputs import cloud_bytes, pointcloud2_xyzi
from .history import CloudHistoryWriter


def atomic_bytes(path, payload):
    """Durable fallback for filesystems without links; no runtime dependency.

    The ROS temporary CLI bundle includes fusion modules only. Normal same-
    filesystem publication uses the link below and does not copy these bytes.
    """
    path = Path(path)
    fd, temporary = tempfile.mkstemp(prefix='.' + path.name, dir=path.parent)
    try:
        with os.fdopen(fd, 'wb') as target:
            target.write(payload)
            target.flush()
            os.fsync(target.fileno())
        os.replace(temporary, path)
    finally:
        Path(temporary).unlink(missing_ok=True)


def _publish_disk_cloud(history, output, cloud):
    """Publish once, then alias the immutable slot for legacy latest readers.

    The ROS callback and history writer are serial. History publication remains
    authoritative; alias failure never publishes an unvalidated latest payload.
    """
    payload = cloud_bytes(cloud)
    entry = history.publish_payload(payload)
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = output.with_name(f".{output.name}.{uuid.uuid4().hex}.tmp")
    linked = False
    try:
        try:
            os.link(history.directory / entry["path"], temporary)
            linked = True
        except OSError as exc:
            if exc.errno not in (errno.EXDEV, errno.EPERM, errno.EOPNOTSUPP,
                                 errno.ENOTSUP, errno.ENOSYS, errno.EMLINK):
                raise
            atomic_bytes(output, payload)
        else:
            os.replace(temporary, output)
    finally:
        if linked:
            try:
                temporary.unlink()
            except FileNotFoundError:
                pass
    return entry


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session", required=True)
    parser.add_argument("--lidar", required=True)
    parser.add_argument("--serial", required=True, help="Observed live device serial, not inferred from topic")
    output = parser.add_mutually_exclusive_group(required=True)
    output.add_argument("--output", help="Latest full cloud NPZ path")
    output.add_argument("--stdout", action="store_true", help="Framed complete NPZ for a host supervisor")
    parser.add_argument("--up-vector", nargs=3, type=float, required=True, metavar=("X", "Y", "Z"))
    parser.add_argument("--timestamp-uncertainty", type=float, default=0.0,
                        help="Known scan/receive timing uncertainty in seconds; included in fusion time gate")
    args = parser.parse_args(argv)
    calibration = load_session(args.session)
    profile = calibration.lidars[args.lidar]
    if profile["serial"] != args.serial:
        parser.error("live lidar serial does not match selected session")
    if not np.isfinite(args.up_vector).all() or not np.isclose(np.linalg.norm(args.up_vector), 1, atol=1e-4):
        parser.error("up-vector must be a finite unit vector in the point cloud frame")
    if not np.isfinite(args.timestamp_uncertainty) or args.timestamp_uncertainty < 0:
        parser.error("timestamp-uncertainty must be finite and nonnegative")
    # These imports exist only in the independently launched ROS environment.
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import PointCloud2
    rclpy.init()
    node = rclpy.create_node("perception_full_cloud_bridge")
    history = None

    def receive(message):
        received = time.monotonic()
        received_unix = time.time()
        if message.header.frame_id != profile["frame"]:
            node.get_logger().error("lidar_frame_mismatch; cloud discarded")
            return
        try:
            xyz, intensity = pointcloud2_xyzi(message)
            cloud = CloudFrame(xyz, args.lidar, args.serial,
                               message.header.frame_id, received, "host_monotonic",
                               full_resolution=True, up_vector=tuple(args.up_vector),
                               timestamp_uncertainty_s=args.timestamp_uncertainty,
                               source="ros_pointcloud2_receive_time",
                               ros_header_timestamp=message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
                               received_unix=received_unix, intensity=intensity,
                               intensity_convention="raw_measured" if intensity is not None else None)
            if args.stdout:
                payload = cloud_bytes(cloud)
                sys.stdout.buffer.write(b"AGPCNPZ1" + struct.pack("!Q", len(payload)) + payload)
                sys.stdout.buffer.flush()
            else:
                _publish_disk_cloud(history, args.output, cloud)
        except (ValueError, OSError) as exc:
            node.get_logger().error(str(exc))

    # Bound backlog to one full scan; dropped scans are never decimated scans.
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)
    try:
        if not args.stdout:
            history = CloudHistoryWriter(Path(args.output).parent, args.lidar)
        node.create_subscription(PointCloud2, profile["topic"], receive, qos)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if history is not None:
                history.close()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
