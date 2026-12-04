"""Gravity alignment and rotation-compensated LiDAR sweeps."""

from collections import deque
from dataclasses import dataclass
from math import atan2, cos, degrees, sin
from threading import Lock

import numpy as np


def yaw_rotation(angle):
    c, s = cos(angle), sin(angle)
    return np.array(((c, -s, 0), (s, c, 0), (0, 0, 1)))


def rotation_vector(vector):
    angle = np.linalg.norm(vector)
    if angle < 1e-9:
        return np.eye(3)
    x, y, z = vector / angle
    skew = np.array(((0, -z, y), (z, 0, -x), (-y, x, 0)))
    return np.eye(3) + sin(angle) * skew + (1 - cos(angle)) * (skew @ skew)


def level_correction(up):
    axis = np.cross(up, (0, 0, 1))
    length = np.linalg.norm(axis)
    if length < 1e-9:
        return np.array((np.pi, 0, 0)) if up[2] < 0 else np.zeros(3)
    return axis * (atan2(length, up[2]) / length)


class Attitude:
    def __init__(self):
        self.world_from_lidar = np.eye(3)
        self.samples = deque(maxlen=700)
        self.lock = Lock()
        self.valid = False

    def push(self, stamp, received, acceleration, angular_rate):
        acc = np.asarray(acceleration, dtype=float)
        gyro = np.asarray(angular_rate, dtype=float)
        norm = np.linalg.norm(acc)
        gravity_is_reliable = 0.75 <= norm <= 1.25 or 7.35 <= norm <= 12.26
        with self.lock:
            if self.samples:
                last_stamp, last_receipt, _ = self.samples[-1]
                dt = stamp - last_stamp if stamp and last_stamp else received - last_receipt
                if 0 < dt <= 0.1 and np.isfinite(gyro).all():
                    self.world_from_lidar = self.world_from_lidar @ rotation_vector(gyro * dt)
            if gravity_is_reliable:
                correction = level_correction(self.world_from_lidar @ (acc / norm))
                self.world_from_lidar = rotation_vector(correction * (0.15 if self.valid else 1.0)) @ self.world_from_lidar
                self.valid = True
            self.samples.append((stamp, received, self.world_from_lidar.copy()))

    def at(self, stamp, received):
        with self.lock:
            if not self.samples:
                return np.eye(3), 0.0, False
            latest = self.samples[-1]
            use_stamp = stamp and latest[0] and abs(stamp - latest[0]) < 1.0
            field = 0 if use_stamp else 1
            now = stamp if use_stamp else received
            state = min(self.samples, key=lambda sample: abs(sample[field] - now))
            world = state[2]
            valid = self.valid and abs(state[field] - now) < 0.25
        yaw = atan2(world[1, 0], world[0, 0])
        return yaw_rotation(-yaw) @ world, yaw, valid


@dataclass(frozen=True)
class PreparedCloud:
    single: np.ndarray
    sweeps: np.ndarray
    level_from_lidar: np.ndarray
    pose: dict


def plane_peak(heights, lowest=False):
    if len(heights) < 15:
        return None
    bins = np.floor(heights / 0.05).astype(np.int32)
    origin = bins.min() - 1
    histogram = np.bincount(bins - origin, minlength=bins.max() - origin + 2)
    peaks = (histogram[1:-1] >= histogram[:-2]) & (histogram[1:-1] >= histogram[2:])
    minimum = max(15, 0.025 * len(heights), 0.25 * histogram.max())
    candidates = np.flatnonzero(peaks & (histogram[1:-1] >= minimum)) + 1
    if not len(candidates):
        return None
    bin_index = candidates[0] if lowest else candidates[np.argmax(histogram[candidates])]
    center = (origin + bin_index + 0.5) * 0.05
    return float(np.median(heights[np.abs(heights - center) <= 0.05]))


class GroundCloud:
    def __init__(self, attitude=None, initial_height=0.45):
        self.attitude = attitude if attitude is not None else Attitude()
        self.frames = deque(maxlen=5)
        self.floor = -initial_height
        self.last_floor_check = None
        self.ceiling = None

    def process(self, xyzi, stamp, received, sweeps=3, ceiling_z=2.15):
        level, yaw, attitude_valid = self.attitude.at(stamp, received)
        current = np.asarray(xyzi, dtype=np.float32).copy()
        current[:, :3] = current[:, :3] @ level.astype(np.float32).T
        radius = np.hypot(current[:, 0], current[:, 1])
        near = current[(radius >= 0.5) & (radius <= 6.0), 2]
        candidate = plane_peak(near[(near >= -12) & (near <= 0.1)], lowest=True)
        if candidate is not None:
            self.floor = (self.floor + 0.16 * np.clip(candidate - self.floor, -0.35, 0.35)
                          if self.last_floor_check is not None else candidate)
            self.last_floor_check = received
        ceiling = plane_peak(near[(near >= self.floor + 1.8) & (near <= self.floor + 12)])
        if ceiling is not None:
            height = ceiling - self.floor
            self.ceiling = height if self.ceiling is None else 0.2 * height + 0.8 * self.ceiling

        now = stamp if stamp else received
        if self.frames and (now <= self.frames[-1][0] or now - self.frames[-1][0] > 0.5):
            self.frames.clear()
        self.frames.append((now, yaw, self.floor, current))
        combined = []
        for then, old_yaw, old_floor, stored in list(self.frames)[-max(1, min(5, sweeps)):]:
            if now - then > 0.65:
                continue
            evolved = np.empty((len(stored), 5), dtype=np.float32)
            delta = old_yaw - yaw
            evolved[:, :3] = (stored[:, :3] @ yaw_rotation(delta).astype(np.float32).T
                              if abs(delta) > 1e-5 else stored[:, :3])
            evolved[:, 2] -= old_floor
            evolved[:, 3] = stored[:, 3]
            evolved[:, 4] = now - then
            if ceiling_z is not None:
                evolved = evolved[evolved[:, 2] <= ceiling_z]
            combined.append(evolved)
        roll = atan2(level[2, 1], level[2, 2])
        pitch = atan2(-level[2, 0], np.hypot(level[2, 1], level[2, 2]))
        pose = {'roll_deg': degrees(roll), 'pitch_deg': degrees(pitch), 'uav_height_m': float(-self.floor),
                'ceiling_height_m': self.ceiling, 'imu_valid': attitude_valid,
                'floor_valid': self.last_floor_check is not None and received - self.last_floor_check < 1.0,
                'level_from_lidar': level.tolist(), 'heading_rad': yaw}
        return PreparedCloud(combined[-1][:, :4], np.concatenate(combined), level, pose)


def stamp_seconds(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9
