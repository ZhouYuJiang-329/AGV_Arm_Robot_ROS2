"""Full-resolution chessboard detection with consistent corner numbering."""

import cv2
import numpy as np


def origin_contrast(gray, corners, pattern):
    """Compare the two diagonals of the four cells around the first corner."""
    columns, rows = pattern
    grid = np.asarray(corners).reshape(rows, columns, 2)
    origin = grid[0, 0]
    u, v = grid[0, 1]-origin, grid[1, 0]-origin
    if min(np.linalg.norm(u), np.linalg.norm(v)) < 4:
        return 0.0
    values = [cv2.getRectSubPix(gray, (3, 3), tuple(origin + a*u + b*v)).mean()
              for a, b in [(-0.4, -0.4), (0.4, 0.4), (-0.4, 0.4), (0.4, -0.4)]]
    return float(values[0]+values[1]-values[2]-values[3])


def calibration_corners(gray, pattern):
    """Try SB, then the preview's classic detector with subpixel refinement.

    For mixed-parity boards (including 11x8), reversing corner numbering swaps
    the first corner's cell colours. Select the white diagonal to keep both
    algorithms on the same physical origin. Symmetric boards retain SB only.
    """
    found, corners = cv2.findChessboardCornersSB(gray, pattern,
        flags=cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE)
    method = 'SB'
    mixed_parity = sum(pattern) % 2 == 1
    if not found and mixed_parity:
        found, corners = cv2.findChessboardCorners(gray, pattern,
            flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        method = 'classic_subpix'
        if not found:
            search = cv2.resize(gray, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
            found, corners = cv2.findChessboardCorners(search, pattern,
                flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
            if found:
                corners = corners/2.0
                method = 'classic_2x_subpix'
        if found:
            corners = cv2.cornerSubPix(gray, corners, (3, 3), (-1, -1),
                (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 40, 0.001))
    if not found or corners is None or len(corners) != pattern[0]*pattern[1]:
        return None, method
    corners = np.asarray(corners, dtype=np.float32).reshape(-1, 1, 2)
    if not np.isfinite(corners).all():
        return None, method
    if mixed_parity:
        if origin_contrast(gray, corners, pattern) < 0:
            corners = corners[::-1].copy()
        if origin_contrast(gray, corners, pattern) < 20:
            return None, method  # Too small/washed out to verify the origin.
    return corners, method
