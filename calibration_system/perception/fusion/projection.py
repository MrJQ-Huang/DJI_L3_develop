"""Float64 pinhole projection without the usual projectPoints Jacobian.

The coefficient order and arithmetic follow OpenCV 4.12.0 projectPoints:
https://github.com/opencv/opencv/blob/4.12.0/modules/calib3d/src/calibration_base.cpp#L728-L759
Only camera-frame XYZ and OpenCV's pinhole distortion vectors are accepted;
this is not a fisheye model. No points are filtered, clipped or sampled here.
"""
import numpy as np


def _opencv_pixels(points, K, D):
    import cv2

    # Python's projectPoints binding also returns a Jacobian. Keep this cost
    # on the compatibility path rather than approximating an unknown model.
    return cv2.projectPoints(
        np.ascontiguousarray(points), np.zeros(3), np.zeros(3), K, D,
    )[0].reshape(-1, 2)


def project_pixels(points, K, D):
    """Return one float64 raw-image pixel per camera-frame point, in order.

    ``points`` is Nx3, ``K`` is 3x3, and ``D`` is None, empty, or an OpenCV
    coefficient vector. Fast paths cover 4/5/8/12 coefficients (including
    rational and thin-prism distortion). All 14-coefficient vectors, unknown
    coefficient lengths/shapes, and nonfinite/singular arithmetic fall back
    to cv2.projectPoints, preserving its errors and nonfinite results.

    Like OpenCV, only fx/fy/cx/cy are used from K (not skew), and Z=0 uses
    inverse depth 1. Negative depths and off-image pixels are retained.
    Empty Nx3 input returns an empty (0, 2) float64 array. Inputs are not mutated.
    """
    points = np.asarray(points, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("points must have shape (N, 3)")
    if not len(points):
        return np.empty((0, 2), dtype=np.float64)
    K = np.asarray(K, dtype=np.float64)
    D = None if D is None else np.asarray(D, dtype=np.float64)
    vector = D is None or D.size == 0 or (
        D.ndim == 1 or (D.ndim == 2 and 1 in D.shape)
    )
    count = 0 if D is None else D.size
    if (K.shape != (3, 3) or not vector or count not in (0, 4, 5, 8, 12)
            or not np.isfinite(K).all() or not np.isfinite(points).all()
            or (D is not None and not np.isfinite(D).all())):
        return _opencv_pixels(points, K, D)
    # OpenCV pads omitted coefficients with zeros. Do not reorder this into
    # Horner form: matching its evaluation order limits round-off differences.
    k = np.zeros(12, dtype=np.float64)
    if count:
        k[:count] = D.reshape(-1)
    with np.errstate(divide="ignore", invalid="ignore", over="ignore"):
        inverse_z = np.ones(len(points), dtype=np.float64)
        np.divide(1., points[:, 2], out=inverse_z, where=points[:, 2] != 0)
        x = points[:, 0] * inverse_z
        y = points[:, 1] * inverse_z
        xx, yy = x * x, y * y
        r2 = xx + yy
        r4 = r2 * r2
        r6 = r4 * r2
        a1 = 2 * x * y
        a2 = r2 + 2 * xx
        a3 = r2 + 2 * yy
        radial = 1 + k[0] * r2 + k[1] * r4 + k[4] * r6
        inverse_radial = 1 / (1 + k[5] * r2 + k[6] * r4 + k[7] * r6)
        xd = x * radial * inverse_radial + k[2] * a1 + k[3] * a2 + k[8] * r2 + k[9] * r4
        yd = y * radial * inverse_radial + k[2] * a3 + k[3] * a1 + k[10] * r2 + k[11] * r4
        pixels = np.empty((len(points), 2), dtype=np.float64)
        pixels[:, 0] = xd * K[0, 0] + K[0, 2]
        pixels[:, 1] = yd * K[1, 1] + K[1, 2]
    # OpenCV applies an identity tilt matrix even without tilt: its IEEE
    # propagation at a pole/overflow can differ from the simplified formula.
    if not np.isfinite(pixels).all():
        return _opencv_pixels(points, K, D)
    return pixels
