"""Explicit geometry, ordered XYZ preparation, and PointCloud2 wire decoding."""
import numpy as np
from types import SimpleNamespace

ROI = np.array([0., -40.96, -4., 76.8, 40.96, 4.])
CLASSES = {1: 'Vehicle', 2: 'Pedestrian', 3: 'Cyclist'}
DETECTION_XY = (0., -4., 10., 4.)  # xmin, ymin, xmax, ymax; metres, inclusive


def rigid_transform(value=None):
    t = np.eye(4) if value is None else np.asarray(value, dtype=np.float64)
    if (t.shape != (4, 4) or not np.isfinite(t).all()
            or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-9)
            or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(t[:3, :3]), 1., atol=1e-6)):
        raise ValueError('model_from_input must be a finite rigid 4x4 metre transform')
    return t


def crop_mask(points):
    p = np.asarray(points, dtype=np.float64)
    h = np.degrees(np.arctan2(p[:, 1], p[:, 0]))
    v = np.degrees(np.arctan2(p[:, 2], np.hypot(p[:, 0], p[:, 1])))
    fov = (h >= -60) & (h <= 60) & (v >= -12.5) & (v <= 2.4)
    roi = ((p >= ROI[:3]) & (p < ROI[3:])).all(axis=1)
    return fov, roi


def prepare_xyz(xyz, model_from_input=None):
    input_is_f32 = np.asarray(xyz).dtype == np.float32
    p = np.asarray(xyz, dtype=np.float64)
    if p.ndim != 2 or p.shape[1] != 3:
        raise ValueError('Expected Nx3 XYZ, without intensity or batch index')
    t = rigid_transform(model_from_input)
    counts = dict(raw=len(p))
    p = p[np.isfinite(p).all(axis=1)]
    counts['finite'] = len(p)
    p = p[np.linalg.norm(p, axis=1) > 1e-6]
    counts['nonzero'] = len(p)
    identity = np.array_equal(t, np.eye(4))
    moved = p if identity else p @ t[:3, :3].T + t[:3, 3]
    counts['transformed'] = len(moved)
    fov, roi = crop_mask(moved)
    counts['roi_only'] = int(roi.sum())
    counts['fov_only'] = int(fov.sum())
    selected = np.ascontiguousarray(moved[fov & roi], dtype=np.float32)
    # Float32 conversion must not round a retained point across an upper bound.
    if identity and input_is_f32:
        # Casting original float32 -> float64 -> float32 cannot cross a boundary.
        counts['float32_boundary_rejected'] = 0
    else:
        f32_fov, f32_roi = crop_mask(selected)
        counts['float32_boundary_rejected'] = int((~(f32_fov & f32_roi)).sum())
        selected = np.ascontiguousarray(selected[f32_fov & f32_roi])
    counts['final'] = len(selected)
    counts['removed_nonfinite'] = counts['raw'] - counts['finite']
    counts['removed_zero'] = counts['finite'] - counts['nonzero']
    counts['removed_fov'] = counts['transformed'] - counts['fov_only']
    counts['removed_roi_after_fov'] = int((fov & ~roi).sum())
    return moved, selected, counts


def detection_mask(xyz, bounds=DETECTION_XY):
    """Closed XY rectangle; Z and angular limits remain the trained model's."""
    p = np.asarray(xyz)
    x0, y0, x1, y1 = bounds
    if not (np.isfinite(bounds).all() and x0 < x1 and y0 < y1):
        raise ValueError('Invalid detection XY bounds')
    return ((p[:, 0] >= x0) & (p[:, 0] <= x1)
            & (p[:, 1] >= y0) & (p[:, 1] <= y1))


def prepare_detection(xyz, model_from_input=None, bounds=DETECTION_XY):
    moved, display, counts = prepare_xyz(xyz, model_from_input)
    model = np.ascontiguousarray(display[detection_mask(display, bounds)])
    counts['display_fov'] = counts['final']
    counts['removed_detection_xy'] = len(display)-len(model)
    counts['final'] = len(model)
    return moved, display, model, counts


def restrict_predictions(prediction, bounds=DETECTION_XY):
    """Dense heads can emit empty-area proposals: enforce the requested center ROI."""
    keep = detection_mask(prediction['pred_boxes'][:, :3], bounds)
    return {k: v[keep] for k, v in prediction.items()}


def decode_wire(metadata, payload):
    # Reuse the project's checked decoder, including row padding and endian.
    from calibration_system.perception.fusion.inputs import pointcloud2_xyz
    message = SimpleNamespace(**{k: metadata[k] for k in
        ('width', 'height', 'point_step', 'row_step', 'is_bigendian')},
        fields=[SimpleNamespace(**f) for f in metadata['fields']], data=payload)
    return np.ascontiguousarray(pointcloud2_xyz(message), dtype=np.float32)


def boxes_to_input(boxes, model_from_input):
    """Return full poses; preserve roll/pitch rather than inventing lidar yaw."""
    from scipy.spatial.transform import Rotation
    boxes = np.asarray(boxes, dtype=float).reshape(-1, 7)
    inverse = np.linalg.inv(rigid_transform(model_from_input))
    centers = boxes[:, :3] @ inverse[:3, :3].T + inverse[:3, 3]
    if not len(boxes):
        return centers, np.empty((0, 4))
    rotations = inverse[:3, :3][None] @ Rotation.from_euler('z', boxes[:, 6]).as_matrix()
    quaternions = Rotation.from_matrix(rotations).as_quat() if len(boxes) else np.empty((0, 4))
    return centers, quaternions
