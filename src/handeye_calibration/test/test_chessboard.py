"""SB/classic compatibility, full-grid checks and continuation of saved data."""

import cv2
import numpy as np

from handeye_calibration.chessboard import calibration_corners, origin_contrast


def test_sb_failure_falls_back_without_reversing_physical_origin(monkeypatch):
    gray = np.full((480, 640), 255, np.uint8)
    for row in range(9):
        for col in range(12):
            if (row+col) % 2 == 0:
                gray[60+40*row:100+40*row, 80+40*col:120+40*col] = 0
    sb, detector = calibration_corners(gray, (11, 8))
    assert detector == 'SB' and sb is not None
    monkeypatch.setattr(cv2, 'findChessboardCornersSB', lambda *a, **k: (False, None))
    classic, detector = calibration_corners(gray, (11, 8))
    assert detector == 'classic_subpix' and len(classic) == 88
    assert origin_contrast(gray, sb, (11, 8)) > 20
    assert origin_contrast(gray, classic, (11, 8)) > 20
    assert np.max(np.linalg.norm(sb-classic, axis=2)) < 0.5
    blank, _ = calibration_corners(np.full_like(gray, 255), (11, 8))
    assert blank is None


def test_resume_restores_existing_sample_and_directory(tmp_path):
    import json
    import rclpy
    from rclpy.parameter import Parameter
    from handeye_calibration.node import HandeyeNode
    rclpy.init()
    original = resumed = None
    try:
        original = HandeyeNode([Parameter('output_directory', value=str(tmp_path))])
        saved = original.session
        saved['samples'] = [{'stamp_ns': 123, 'split': 'training',
            'T_base_tool': np.eye(4).tolist(), 'T_camera_board': np.eye(4).tolist(),
            'corners': [[0.0, 0.0]]*88, 'reprojection_error_px': 0.2,
            'image_prefix': '000_training'}]
        path = original.directory / 'session.json'
        path.write_text(json.dumps(saved))
        original.destroy_node()
        original = None
        resumed = HandeyeNode([Parameter('output_directory', value=str(tmp_path)),
            Parameter('resume_session_path', value=str(path))])
        assert resumed.directory == path.parent
        assert resumed.session['samples'] == saved['samples']
        assert len(list(tmp_path.iterdir())) == 1
    finally:
        if original is not None:
            original.destroy_node()
        if resumed is not None:
            resumed.destroy_node()
        rclpy.shutdown()


def test_enlarged_search_maps_corners_back_before_pose_estimation(monkeypatch):
    gray = np.full((480, 640), 255, np.uint8)
    for row in range(9):
        for col in range(12):
            if (row+col) % 2 == 0:
                gray[60+40*row:100+40*row, 80+40*col:120+40*col] = 0
    expected, _ = calibration_corners(gray, (11, 8))
    original = cv2.findChessboardCorners
    widths = []
    def require_larger(image, *args, **kwargs):
        widths.append(image.shape[1])
        return (False, None) if image.shape[1] == 640 else original(image, *args, **kwargs)
    monkeypatch.setattr(cv2, 'findChessboardCornersSB', lambda *a, **k: (False, None))
    monkeypatch.setattr(cv2, 'findChessboardCorners', require_larger)
    actual, method = calibration_corners(gray, (11, 8))
    assert method == 'classic_2x_subpix'
    assert widths == [640, 1280]
    assert np.max(np.linalg.norm(expected-actual, axis=2)) < 0.5
