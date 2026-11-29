"""CPU-only, single real CAM01 image input for experimental BEVFusion CL.

The official v1.4.0 BEV loader decodes RGB, ImageAug3D uses Pillow's RGB
default BICUBIC resize, and Det3DDataPreprocessor keeps that RGB order. The
returned image is ALREADY normalized; do not normalize or swap channels again.
Only official_bottom reproduces the official test augmentation. width_bottom
and center_fill are explicit local crop policies, not six-camera validation.
Matrices use the ALREADY leveled model points: lidar_aug_matrix is identity.
"""
import hashlib
import threading

import numpy as np

FINAL_SHAPE = (256, 704)
MEAN_RGB = (123.675, 116.28, 103.53)
STD_RGB = (58.395, 57.12, 57.375)
POLICIES = ('official_bottom', 'width_bottom', 'center_fill')
MAX_PIXELS = 16_000_000


def _augmentation(width, height, policy):
    if policy not in POLICIES:
        raise ValueError('unsupported_camera_policy:' + str(policy))
    final_h, final_w = FINAL_SHAPE
    scale = .48 if policy == 'official_bottom' else final_w / width
    new_w, new_h = ((int(width * scale), int(height * scale)) if policy == 'official_bottom'
                    else (final_w, round(height * scale)))
    if new_w < 1 or new_h < 1 or new_w * new_h > MAX_PIXELS:
        raise ValueError('camera_resize_exceeds_pixel_budget')
    if policy != 'official_bottom' and (new_w < final_w or new_h < final_h):
        raise ValueError('width_resize_cannot_cover_crop; letterboxing_is_not_enabled')
    crop_x = int(max(0, new_w - final_w) / 2)
    crop_y = int((new_h - final_h) / 2) if policy == 'center_fill' else new_h - final_h
    crop = (crop_x, crop_y, crop_x + final_w, crop_y + final_h)
    matrix = np.eye(4, dtype=np.float32)
    matrix[0, 0] = matrix[1, 1] = scale
    matrix[0, 3], matrix[1, 3] = -crop_x, -crop_y
    return scale, (new_w, new_h), crop, matrix


class _UndistortMaps:
    """One immutable map pair per Geometry; calibration changes replace it."""
    def __init__(self):
        self.lock = threading.Lock()
        self.key = self.maps = None
        self.builds = 0

    def get(self, intrinsic, distortion, size, geometry_digest):
        import cv2
        key = (geometry_digest, size, intrinsic.shape, intrinsic.dtype.str, intrinsic.tobytes(),
               distortion.shape, distortion.dtype.str, distortion.tobytes())
        with self.lock:
            hit = key == self.key
            if not hit:
                maps = cv2.initUndistortRectifyMap(intrinsic, distortion, None, intrinsic, size, cv2.CV_16SC2)
                for value in maps:
                    value.flags.writeable = False
                self.key, self.maps = key, maps
                self.builds += 1
            digest = hashlib.sha256(repr(key).encode()).hexdigest()
            return self.maps, dict(cache_hit=hit, cache_key_sha256=digest,
                                   map_type='CV_16SC2', interpolation='INTER_LINEAR',
                                   border='constant_zero', cache_scope='geometry_instance')


def _undistort(image_bgr, geometry, intrinsic, distortion):
    import cv2
    cache = vars(geometry).setdefault('_bevfusion_camera_maps', _UndistortMaps())
    maps, provenance = cache.get(intrinsic, distortion, (image_bgr.shape[1], image_bgr.shape[0]),
                                 getattr(geometry, 'digest', None))
    image = cv2.remap(image_bgr, *maps, interpolation=cv2.INTER_LINEAR,
                      borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    return image, provenance


def prepare_camera(image_bgr, geometry, policy='width_bottom'):
    """Return normalized float32 CHW[3,256,704] and N=1 camera metadata.

    Requires authorized raw CAM01 calibration (camera K/D/size/serial and
    camera_from_model). Undistortion retains K; all extrinsics are referenced
    to model coordinates. No view duplication, aspect warp or LiDAR transform
    is performed here. Image post-augmentation is separate from lidar2img.
    """
    import cv2
    from PIL import Image

    geometry.authorize()
    camera = geometry.camera
    if (not isinstance(image_bgr, np.ndarray) or image_bgr.dtype != np.uint8
            or image_bgr.ndim != 3 or image_bgr.shape[2] != 3 or not image_bgr.size
            or image_bgr.shape[:2] != (camera.height, camera.width)
            or camera.height * camera.width > MAX_PIXELS):
        raise ValueError('camera_requires_exact_calibrated_raw_HWC_uint8_BGR')
    if getattr(camera, 'orientation', 'raw') != 'raw':
        raise ValueError('camera_input_must_have_raw_orientation')
    intrinsic = np.array(camera.K, dtype=np.float64, copy=True)
    distortion = np.array(camera.D, dtype=np.float64, copy=True) if camera.D is not None else np.zeros(5)
    transform = np.array(geometry.camera_from_model, dtype=np.float64, copy=True)
    if (intrinsic.shape != (3, 3) or not np.isfinite(intrinsic).all()
            or intrinsic[0, 0] <= 0 or intrinsic[1, 1] <= 0
            or not np.allclose(intrinsic[2], [0, 0, 1], atol=1e-9, rtol=0)
            or distortion.size not in (4, 5, 8, 12, 14) or not np.isfinite(distortion).all()
            or transform.shape != (4, 4) or not np.isfinite(transform).all()
            or not np.allclose(transform[3], [0, 0, 0, 1], atol=1e-9, rtol=0)
            or not np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=5e-4, rtol=0)
            or not np.isclose(np.linalg.det(transform[:3, :3]), 1., atol=5e-4, rtol=0)):
        raise ValueError('camera_calibration_must_be_finite_pinhole_and_rigid')
    scale, resize_dims, crop, augmentation = _augmentation(camera.width, camera.height, policy)
    undistorted, map_provenance = (_undistort(image_bgr, geometry, intrinsic, distortion)
                                   if np.any(distortion) else (image_bgr, dict(skipped_zero_distortion=True)))
    rgb = cv2.cvtColor(undistorted, cv2.COLOR_BGR2RGB)
    # Explicit BICUBIC is exactly Pillow's default for ImageAug3D's RGB image.
    pil = Image.fromarray(rgb).resize(resize_dims, resample=Image.Resampling.BICUBIC)
    pixels = np.asarray(pil.crop(crop).rotate(0), dtype=np.float32)
    chw = pixels.transpose(2, 0, 1)
    normalized = np.ascontiguousarray((chw - np.asarray(MEAN_RGB, np.float32)[:, None, None])
                                     / np.asarray(STD_RGB, np.float32)[:, None, None])
    cam2img = np.eye(4, dtype=np.float64)
    cam2img[:3, :3] = intrinsic
    cam2lidar = np.linalg.inv(transform)
    lidar2img = cam2img @ transform
    metadata = dict(lidar2img=[lidar2img.astype(np.float32)], cam2img=[cam2img.astype(np.float32)],
                    cam2lidar=[cam2lidar.astype(np.float32)], img_aug_matrix=[augmentation],
                    lidar_aug_matrix=np.eye(4, dtype=np.float32))
    geometry.authorize()  # Reject calibration/session invalidation during CPU work.
    provenance = dict(schema='bevfusion-single-camera-input-v1', camera='cam1', camera_serial=camera.serial,
                      num_views=1, view_duplication=False, policy=policy,
                      official_test_augmentation=policy == 'official_bottom',
                      scope='single real CAM01 experimental adaptation; not an official six-camera layout',
                      raw_shape=list(image_bgr.shape), output_shape=list(normalized.shape),
                      resize_scale=scale, resize_dims=list(resize_dims), crop_xyxy=list(crop),
                      crop_bounds_undistorted_xyxy=[value / scale for value in crop],
                      color_input='BGR', color_model='RGB', undistort='OpenCV same original K',
                      undistortion_applied=bool(np.any(distortion)), pil_resize='BICUBIC',
                      undistort_map=map_provenance,
                      mean_rgb=list(MEAN_RGB), std_rgb=list(STD_RGB), normalization_applied=True,
                      calibration=dict(K=intrinsic.tolist(), D=distortion.reshape(-1).tolist(),
                                       camera_from_model=transform.tolist(),
                                       cam2lidar=cam2lidar.tolist(), cam2img=cam2img.tolist(),
                                       lidar2img=lidar2img.tolist()),
                      img_aug_matrix=augmentation.tolist(), lidar_aug_matrix=np.eye(4).tolist(),
                      geometry=geometry.provenance())
    return dict(image=normalized, metadata=metadata, provenance=provenance)


def _clip_polygon(polygon, axis, bound, lower):
    result = []
    if not len(polygon):
        return result
    previous = np.asarray(polygon[-1], dtype=float)
    previous_inside = previous[axis] >= bound if lower else previous[axis] <= bound
    for point in polygon:
        current = np.asarray(point, dtype=float)
        inside = current[axis] >= bound if lower else current[axis] <= bound
        if inside != previous_inside:
            fraction = (bound - previous[axis]) / (current[axis] - previous[axis])
            result.append(previous + fraction * (current - previous))
        if inside:
            result.append(current)
        previous, previous_inside = current, inside
    return result


def roi_retention(bbox_xyxy, prepared_camera, coordinate_space='raw'):
    """Estimate ROI content retention by geometry, without a model/confidence.

    For raw distorted boxes, undistort 64 boundary samples per edge with the
    exact saved K/D, then crop their polygon. The metric is projected polygon
    area fraction (an approximation with distortion), not labeled body/3D
    coverage. With zero distortion or undistorted boxes it is exact for a box.
    """
    import cv2
    box = np.asarray(bbox_xyxy, dtype=float)
    provenance = prepared_camera['provenance']
    if (coordinate_space not in ('raw', 'undistorted') or box.shape != (4,)
            or not np.isfinite(box).all() or box[2] <= box[0] or box[3] <= box[1]):
        raise ValueError('ROI requires finite positive xyxy and raw/undistorted coordinate space')
    x1, y1, x2, y2 = box
    corners = np.array([[x1, y1], [x2, y1], [x2, y2], [x1, y2]])
    fractions = np.arange(64, dtype=float)[:, None] / 64
    boundary = np.concatenate([start + fractions * (end - start)
                               for start, end in zip(corners, np.roll(corners, -1, axis=0))])
    calibration = provenance['calibration']
    distortion = np.asarray(calibration['D'], dtype=float)
    distorted = coordinate_space == 'raw' and bool(np.any(distortion))
    if distorted:
        intrinsic = np.asarray(calibration['K'], dtype=float)
        boundary = cv2.undistortPoints(boundary.reshape(-1, 1, 2), intrinsic, distortion, P=intrinsic).reshape(-1, 2)
    matrix = np.asarray(provenance['img_aug_matrix'])
    boundary = boundary @ matrix[:2, :2].T + matrix[:2, 3]
    if not np.isfinite(boundary).all():
        raise ValueError('ROI undistortion produced nonfinite boundary')

    def area(polygon):
        if len(polygon) < 3:
            return 0.
        p = np.asarray(polygon)
        return float(abs(np.dot(p[:, 0], np.roll(p[:, 1], -1)) - np.dot(p[:, 1], np.roll(p[:, 0], -1))) / 2)

    clipped = boundary
    for axis, bound, lower in ((0, 0, True), (0, FINAL_SHAPE[1], False), (1, 0, True), (1, FINAL_SHAPE[0], False)):
        clipped = _clip_polygon(clipped, axis, bound, lower)
    full_area, kept_area = area(boundary), area(clipped)
    if full_area <= 0:
        raise ValueError('ROI has degenerate projected area')
    return dict(fraction=float(np.clip(kept_area / full_area, 0., 1.)),
                metric='projected_boundary_polygon_area_fraction', distortion_approximation=distorted,
                samples_per_edge=64, coordinate_space=coordinate_space,
                projected_bbox_xyxy=[*boundary.min(0).tolist(), *boundary.max(0).tolist()])
