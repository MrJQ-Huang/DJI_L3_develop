"""Rigid-transform math and storage schema for radar extrinsic calibration."""

import numpy as np


POINT_FIELDS = (
    "point_id", "role", "plan", "reference_frame", "reference_x_m",
    "reference_y_m", "reference_z_m", "radar_frame", "radar_x_m",
    "radar_y_m", "radar_z_m", "range_m", "azimuth_deg", "elevation_deg",
    "rcs_dbsm", "ppv_percent", "sample_count", "range_std_m", "x_std_m",
    "y_std_m", "z_std_m", "host_time_ns", "radar_stamp_ns",
)


def rigid_transform(source, target):
    """Return R, t for target = R @ source + t using paired Nx3 points."""
    source = np.asarray(source, dtype=np.float64)
    target = np.asarray(target, dtype=np.float64)
    source_center = source.mean(axis=0)
    target_center = target.mean(axis=0)
    source_zero = source - source_center
    target_zero = target - target_center
    if np.linalg.matrix_rank(source_zero) < 2 or np.linalg.matrix_rank(target_zero) < 2:
        raise RuntimeError("标定点接近共线；需要增加左右位置或不同高度位置")
    u, _singular, vt = np.linalg.svd(source_zero.T @ target_zero)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1, :] *= -1
        rotation = vt.T @ u.T
    translation = target_center - rotation @ source_center
    return rotation, translation


def rotation_to_rpy(rotation):
    pitch = np.arctan2(-rotation[2, 0], np.hypot(rotation[0, 0], rotation[1, 0]))
    if abs(np.cos(pitch)) > 1e-8:
        roll = np.arctan2(rotation[2, 1], rotation[2, 2])
        yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
    else:
        roll = np.arctan2(-rotation[1, 2], rotation[1, 1])
        yaw = 0.0
    return np.array([roll, pitch, yaw])


def rotation_to_quaternion(rotation):
    trace = np.trace(rotation)
    if trace > 0:
        scale = np.sqrt(trace + 1.0) * 2
        qw, qx = 0.25 * scale, (rotation[2, 1] - rotation[1, 2]) / scale
        qy = (rotation[0, 2] - rotation[2, 0]) / scale
        qz = (rotation[1, 0] - rotation[0, 1]) / scale
    else:
        index = int(np.argmax(np.diag(rotation)))
        if index == 0:
            scale = np.sqrt(1 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2
            qw = (rotation[2, 1] - rotation[1, 2]) / scale
            qx, qy, qz = 0.25 * scale, (rotation[0, 1] + rotation[1, 0]) / scale, (rotation[0, 2] + rotation[2, 0]) / scale
        elif index == 1:
            scale = np.sqrt(1 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2
            qw = (rotation[0, 2] - rotation[2, 0]) / scale
            qx, qy, qz = (rotation[0, 1] + rotation[1, 0]) / scale, 0.25 * scale, (rotation[1, 2] + rotation[2, 1]) / scale
        else:
            scale = np.sqrt(1 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2
            qw = (rotation[1, 0] - rotation[0, 1]) / scale
            qx, qy, qz = (rotation[0, 2] + rotation[2, 0]) / scale, (rotation[1, 2] + rotation[2, 1]) / scale, 0.25 * scale
    return np.array([qx, qy, qz, qw])
