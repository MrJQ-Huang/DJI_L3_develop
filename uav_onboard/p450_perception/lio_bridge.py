"""Pair deskewed FAST-LIO scans with odometry and the corresponding raw ground frame."""

from collections import deque
from dataclasses import dataclass
from pathlib import Path
import struct
from threading import Lock

import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from std_msgs.msg import Header
import yaml


SECOND = 1_000_000_000
CALIB = Path(__file__).resolve().parent / 'calib' / 'fastlio_mid360.yaml'


def stamp_ns(header):
    return header.stamp.sec * SECOND + header.stamp.nanosec


def rigid(rotation, translation):
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = translation
    return result


def inverse(transform):
    rotation = transform[:3, :3].T
    return rigid(rotation, -rotation @ transform[:3, 3])


def transform_points(transform, xyz):
    return xyz @ transform[:3, :3].T + transform[:3, 3]


def load_body_from_lidar():
    params = yaml.safe_load(CALIB.read_text())['/**']['ros__parameters']
    return rigid(np.array(params['mapping.extrinsic_R']).reshape(3, 3),
                 params['mapping.extrinsic_T'])


def body_from_ground(body_from_lidar, pose):
    return body_from_lidar @ inverse(rigid(pose['level_from_lidar'], [0., 0., pose['uav_height_m']]))


@dataclass(frozen=True)
class RawScan:
    header: object
    points: np.ndarray
    count: int
    end_ns: int
    points_5d: object = None
    base_ns: int = 0

    @classmethod
    def from_serialized(cls, message):
        """Read the native message without allocating one ROS Python object per point."""
        if message[:4] not in (b'\x00\x01\x00\x00', b'\x00\x00\x00\x00'):
            raise ValueError('Expected CDR1 LivoxCustomMsg')
        byte_order = '<' if message[1] else '>'
        sec, nsec, name_length = struct.unpack_from(byte_order + 'iII', message, 4)
        name_end = 16 + name_length
        if not name_length or name_end > len(message) or message[name_end - 1] != 0:
            raise ValueError('Invalid Livox frame name')
        header = Header(frame_id=message[16:name_end-1].decode())
        header.stamp.sec, header.stamp.nanosec = sec, nsec
        timebase_start = 4 + ((name_end - 4 + 7) & ~7)
        timebase, point_num, count = struct.unpack_from(byte_order + 'QI4xI', message, timebase_start)
        point_start = timebase_start + 20
        if point_num != count or (count and point_start + 20 * count - 1 > len(message)):
            raise ValueError('Truncated or inconsistent Livox point sequence')
        base_ns = int(timebase or stamp_ns(header))
        if not count:
            return cls(header, np.empty((0, 4), dtype=np.float32), count, base_ns,
                       np.empty((0, 5), dtype=np.float32), base_ns)
        dtype = np.dtype({'names': ('offset_time', 'x', 'y', 'z', 'reflectivity'),
                          'formats': (byte_order + 'u4', byte_order + 'f4', byte_order + 'f4',
                                      byte_order + 'f4', 'u1'),
                          'offsets': (0, 4, 8, 12, 16), 'itemsize': 17})
        packed = np.ndarray((count,), dtype=dtype, buffer=message, offset=point_start, strides=(20,))
        data5 = np.empty((count, 5), dtype=np.float32)
        for index, name in enumerate(('x', 'y', 'z', 'reflectivity')):
            data5[:, index] = packed[name]
        data5[:, 4] = packed['offset_time'] * np.float32(1e-9)
        valid5 = data5[np.isfinite(data5[:, :4]).all(axis=1)]
        return cls(header, valid5[:, :4], count,
                   base_ns + int(packed['offset_time'].max()), valid5, base_ns)


@dataclass(frozen=True)
class Odometry:
    stamp: int
    position: np.ndarray
    quaternion: np.ndarray
    velocity: np.ndarray
    reset_id: int

    @property
    def transform(self):
        return rigid(Rotation.from_quat(self.quaternion).as_matrix(), self.position)


@dataclass(frozen=True)
class ScanReference:
    end_ns: int
    receipt: float
    received_ns: int
    pose: dict


class LioBridge:
    def __init__(self, extrinsic=None):
        self.body_from_lidar = load_body_from_lidar() if extrinsic is None else extrinsic
        self.raw = deque(maxlen=30)
        self.odometry = deque(maxlen=40)
        self.clouds = deque(maxlen=8)
        self.reset_id = 0
        self.lock = Lock()
        self.last_cloud_ns = -1

    def add_raw(self, scan):
        with self.lock:
            self.raw.append(scan)

    def add_cloud(self, cloud):
        if cloud.width and cloud.header.frame_id.endswith('/lidar_link'):
            with self.lock:
                self.clouds.append((stamp_ns(cloud.header), cloud))

    def add_odometry(self, msg):
        value = msg.pose.pose
        if (msg.header.frame_id, msg.child_frame_id) != ('camera_init', 'body'):
            return
        position = np.array([value.position.x, value.position.y, value.position.z])
        q = value.orientation
        quaternion = np.array([q.x, q.y, q.z, q.w])
        norm = np.linalg.norm(quaternion)
        stamp = stamp_ns(msg.header)
        if stamp <= 0 or not np.isfinite(position).all() or not np.isfinite(norm) or norm < .5:
            return
        with self.lock:
            velocity = np.zeros(3)
            if self.odometry:
                last = self.odometry[-1]
                if stamp == last.stamp:
                    return
                dt = (stamp - last.stamp) / SECOND
                delta = position - last.position
                if not 0 < dt < .75 or np.linalg.norm(delta) > .65 + 16.0 * dt:
                    self.reset_id += 1
                    self.raw.clear()
                    self.odometry.clear()
                    self.clouds.clear()
                    self.last_cloud_ns = -1
                else:
                    velocity = delta / dt
            sample = Odometry(stamp, position, quaternion / norm, velocity, self.reset_id)
            self.odometry.append(sample)
            return sample

    @staticmethod
    def interpolate(samples, stamp):
        before = [sample for sample in samples if sample.stamp <= stamp]
        after = [sample for sample in samples if sample.stamp >= stamp]
        if before and after:
            a, b = before[-1], after[0]
            if a is b:
                return a
            span = b.stamp - a.stamp
            if span > int(.25 * SECOND) or a.reset_id != b.reset_id:
                return None
            weight = (stamp - a.stamp) / span
            rot = Slerp([0., 1.], Rotation.from_quat([a.quaternion, b.quaternion]))(weight)
            return Odometry(stamp, (1 - weight) * a.position + weight * b.position,
                            rot.as_quat(), (1 - weight) * a.velocity + weight * b.velocity, a.reset_id)
        nearest = min(samples, key=lambda sample: abs(sample.stamp - stamp), default=None)
        if nearest is not None and abs(nearest.stamp - stamp) <= 24_000_000:
            return nearest
        return None

    def select_scan(self, receipt):
        with self.lock:
            poses = {sample.stamp: sample for sample in self.odometry}
            for stamp, cloud in reversed(self.clouds):
                if stamp <= self.last_cloud_ns:
                    continue
                odom_sample = poses.get(stamp) or self.interpolate(self.odometry, stamp)
                if odom_sample is None:
                    continue
                match = min(self.raw, key=lambda item: abs(item.end_ns - stamp), default=None)
                if match is None or abs(match.end_ns - stamp) >= 50_000_000 or receipt - match.receipt > .55:
                    continue
                self.last_cloud_ns = stamp
                return cloud, odom_sample, match
        return None

    def fallback_odometry(self, stamp_ns_val):
        with self.lock:
            if not self.odometry:
                return None
            return self.interpolate(self.odometry, stamp_ns_val)

    def move_tracks(self, result, current, body_from_current_ground):
        if result is None:
            return []
        tracks, _, _, _, reference = result
        with self.lock:
            previous = self.interpolate(self.odometry, reference.end_ns)
        if previous is None or current.reset_id != previous.reset_id:
            return []
        transform = (inverse(current.transform @ body_from_current_ground) @ previous.transform
                     @ body_from_ground(self.body_from_lidar, reference.pose))
        output = []
        for track in tracks:
            center = transform_points(transform, np.array(track['box'][:3]))
            axis = transform[:3, :3] @ [np.cos(track['yaw']), np.sin(track['yaw']), 0.]
            yaw = float(np.arctan2(axis[1], axis[0]))
            box = [*center.tolist(), *track['box'][3:6], yaw, track['score']]
            output.append(dict(track, x=box[0], y=box[1], z=box[2], yaw=yaw, box=box,
                               distance_m=float(np.hypot(*center[:2])),
                               bearing_deg=float(np.degrees(np.arctan2(center[1], center[0]))),
                               observation_stamp_s=reference.end_ns / SECOND))
        return output

    def metadata(self, odom, transform, valid):
        return dict(valid=bool(valid), reset_id=odom.reset_id,
                    frame_id='uav_lio_world', child_frame_id='uav_body', stamp_s=odom.stamp / SECOND,
                    pos_m=odom.position.tolist(), quat_xyzw=odom.quaternion.tolist(),
                    twist_mps=odom.velocity.tolist(), body_from_ground_frame=transform.tolist(),
                    degenerated=not valid)
