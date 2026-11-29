"""Consistent complete-board detection for capture, solving and validation."""
import cv2
import numpy as np


PATTERN = (9, 6)  # 10 x 7 squares, not 10 x 7 inner corners.


def find_chessboard(gray):
    """Keep original pixel coordinates and require all 54 finite corners."""
    def search(image, flags=0):
        found, corners = cv2.findChessboardCornersSB(image, PATTERN, flags=flags)
        if (found and corners is not None and np.asarray(corners).size == 108
                and np.isfinite(corners).all()):
            return True, np.asarray(corners, dtype=np.float32).reshape(-1, 1, 2)
        return False, None

    found, corners = search(gray)
    if found:
        return found, corners
    flags = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    found, corners = search(gray, flags)
    if found:
        return found, corners
    # Local contrast only; never resize, undistort or alter the saved original.
    return search(cv2.createCLAHE(clipLimit=2., tileGridSize=(8, 8)).apply(gray), flags)
