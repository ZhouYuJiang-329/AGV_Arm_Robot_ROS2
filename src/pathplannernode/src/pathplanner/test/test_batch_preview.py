import json
from unittest.mock import Mock

import cv2
import numpy as np
from geometry_msgs.msg import Point, Pose, Quaternion
from std_msgs.msg import Header
from visualization_msgs.msg import Marker

from pathplanner.sam_segmentation import SelectedObject, select_interactive_mask
from pathplanner_ros.batch_execution import confirm_route
from pathplanner_ros.batch_preview import build_batch_markers, save_batch_preview


def test_batch_selector_freezes_edits_and_saves_two_independent_masks(monkeypatch):
    initial = (np.zeros((80, 80, 3), np.uint8), object())
    newer = (initial[0].copy(), object())
    freeze = Mock()
    mouse = Mock()
    for name in ('namedWindow', 'imshow', 'destroyWindow'):
        monkeypatch.setattr(cv2, name, Mock())
    monkeypatch.setattr(cv2, 'setMouseCallback', mouse)
    monkeypatch.setattr(cv2, 'getWindowProperty', lambda *_: 1)

    def click(x, y):
        callback = mouse.call_args.args[1]
        callback(cv2.EVENT_LBUTTONDOWN, x, y, None, None)
        callback(cv2.EVENT_LBUTTONUP, x, y, None, None)

    latest = initial

    def events():
        nonlocal latest
        click(10, 10)
        yield ord('a')
        latest = newer
        click(55, 55)
        yield ord('a')
        yield 9
        yield ord('e')
        click(14, 14)
        yield ord('a')
        yield 13

    steps = events()
    monkeypatch.setattr(cv2, 'waitKey', lambda _: next(steps))

    def segment(frame, points, labels, bbox):
        assert frame is initial
        x, y = points[-1]
        mask = np.zeros((80, 80), np.float32)
        mask[y:y + 8, x:x + 8] = 1
        return mask, {'area': 64}

    frozen, objects = select_interactive_mask(
        initial, segment, lambda: True, latest_frame=lambda: latest, batch=True,
        on_freeze=freeze,
    )
    assert frozen is initial
    freeze.assert_called_once()
    assert [obj.object_id for obj in objects] == [1, 2]
    assert objects[0].points == [(10, 10), (14, 14)]
    assert objects[1].points == [(55, 55)]
    assert not np.any(objects[0].mask * objects[1].mask)


def test_preview_keeps_paths_separate_and_saves_individual_failures(tmp_path):
    header = Header(frame_id='camera_color_frame')
    mask = np.ones((8, 8), np.float32)
    first, second, failed = [
        SelectedObject(i, [], [], None, mask, {'area': 64}) for i in (1, 2, 3)
    ]
    poses = [Pose(position=Point(x=x), orientation=Quaternion(w=1.0)) for x in (1., 2., 5., 6.)]
    results = [(first, poses[:2], None), (second, poses[2:], None), (failed, [], 'empty route')]
    markers = build_batch_markers(header, results).markers
    assert markers[0].action == Marker.DELETEALL
    lines = [marker for marker in markers[1:] if marker.type == Marker.LINE_STRIP]
    assert [(line.id, [point.x for point in line.points]) for line in lines] == [
        (1, [1., 2.]), (2, [5., 6.]),
    ]
    assert lines[0].color != lines[1].color

    output = save_batch_preview(header, results, None, root=tmp_path)
    summary = json.loads((output / 'summary.json').read_text())
    assert summary['frame_id'] == 'camera_color_frame'
    assert len(summary['objects'][1]['scan_poses']) == 2
    assert summary['objects'][2]['error'] == 'empty route'
    assert all((output / entry['mask']).is_file() for entry in summary['objects'])


def test_batch_release_requires_x_instead_of_enter(monkeypatch):
    for name in ('imshow', 'destroyWindow'):
        monkeypatch.setattr(cv2, name, Mock())
    monkeypatch.setattr(cv2, 'getWindowProperty', lambda *_: 1)
    image = np.zeros((120, 480, 3), dtype=np.uint8)
    report = {'object_order': [1, 2], 'objects': [{'status': 'pass'}]}

    for keys, expected in (([13, 27], False), ([13, ord('x')], True)):
        wait_key = Mock(side_effect=keys)
        monkeypatch.setattr(cv2, 'waitKey', wait_key)
        assert confirm_route(image, report, 10, lambda: True) is expected
        assert wait_key.call_count == 2
