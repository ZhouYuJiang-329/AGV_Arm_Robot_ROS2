from copy import deepcopy
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np
import pytest

from pathplanner.sam_segmentation import SamSegmenter, select_interactive_mask, validate_prompts
from pathplanner.utils import postprocess_segmentation_mask


class ArrayTensor:
    def __init__(self, data):
        self.data = data

    def detach(self):
        return self

    def cpu(self):
        return self

    def numpy(self):
        return self.data

    def __len__(self):
        return len(self.data)


def test_candidates_are_validated_in_score_order_and_image_is_cached():
    image = np.zeros((40, 60, 3), dtype=np.uint8)
    target = np.zeros(image.shape[:2], dtype=np.uint8)
    target[5:30, 5:30] = 1
    target[15:20, 15:20] = 0
    target[32:36, 40:46] = 1
    rejected = np.ones_like(target)
    result = SimpleNamespace(
        masks=SimpleNamespace(data=ArrayTensor(np.stack([target, rejected]))),
        boxes=SimpleNamespace(conf=ArrayTensor(np.array([0.6, 0.9]))),
    )
    segmenter = SamSegmenter()
    segmenter.predictor = Mock(return_value=[result])

    points, labels, bbox = [(10, 10), (3, 3)], [1, 0], (0, 0, 55, 36)
    mask, report = segmenter.segment(image, points, labels, bbox)
    assert mask[10, 10] == 1
    assert mask[3, 3] == mask[17, 17] == mask[33, 43] == 0
    assert report['component_count'] == 2
    kwargs = segmenter.predictor.call_args.kwargs
    assert kwargs == {
        'points': [[[10., 10.], [3., 3.]]],
        'labels': [[1, 0]],
        'bboxes': [0., 0., 55., 36.],
        'multimask_output': True,
    }

    segmenter.segment(image, points[:1], labels[:1], bbox)
    segmenter.segment(image.copy(), points, labels, bbox)
    assert segmenter.predictor.set_image.call_count == 2


def test_mask_requires_raw_depth_and_converts_mm_to_pixel_radii():
    mask = np.zeros((50, 50), dtype=np.uint8)
    mask[5:45, 5:45] = 1
    depth = np.where(mask, 1000.0, 0.0)
    mask_options = {
        'safety_margin_mm': 10.0, 'depth_map': depth, 'fx': 500, 'fy': 600,
    }
    _, report = postprocess_segmentation_mask(
        mask, mask.shape, depth_valid_mask=depth > 0, **mask_options
    )
    assert report['shrink_radius_px'] == (5, 6)
    assert report['area'] < report['area_before_shrink']

    raw_valid = np.zeros_like(mask, dtype=bool)
    raw_valid[20:25, 20:25] = True
    with pytest.raises(ValueError, match='有效深度比例过低'):
        postprocess_segmentation_mask(mask, mask.shape, depth_valid_mask=raw_valid, **mask_options)


def test_prompt_validation_accepts_box_only_and_rejects_invalid_points():
    assert validate_prompts((40, 60), bbox=[0, 0, 60, 40]) == ([], [], [0., 0., 60., 40.])
    with pytest.raises(ValueError, match='至少需要一个正提示点'):
        validate_prompts((40, 60), points=[[10, 10]], labels=[0])
    with pytest.raises(ValueError, match='超出图像范围'):
        validate_prompts((40, 60), points=[[60, 10]])


def test_interactive_prompts_can_be_undone_and_confirmed(monkeypatch):
    steps = iter([
        ([(cv2.EVENT_LBUTTONDOWN, 20, 20), (cv2.EVENT_LBUTTONUP, 20, 20)], -1),
        ([(cv2.EVENT_RBUTTONDOWN, 7, 7)], -1),
        ([(cv2.EVENT_LBUTTONDOWN, 5, 5), (cv2.EVENT_LBUTTONUP, 40, 40)], -1),
        ([], ord('u')),
        ([], 13),
    ])
    callback = Mock()
    monkeypatch.setattr(cv2, 'setMouseCallback', callback)
    for name in ('namedWindow', 'imshow', 'destroyWindow'):
        monkeypatch.setattr(cv2, name, Mock())
    monkeypatch.setattr(cv2, 'getWindowProperty', lambda *_: 1)

    def wait_key(_timeout):
        events, key = next(steps)
        on_mouse = callback.call_args.args[1]
        for event, x, y in events:
            on_mouse(event, x, y, None, None)
        return key

    monkeypatch.setattr(cv2, 'waitKey', wait_key)
    image = np.zeros((60, 60, 3), dtype=np.uint8)
    mask = np.ones(image.shape[:2], dtype=np.float32)
    requests = []

    def segment(_frame, points, labels, box):
        requests.append(deepcopy((points, labels, box)))
        return mask

    assert select_interactive_mask((image, None), segment, lambda: True) is mask
    assert [args[1:] for args in requests] == [
        ([1], None), ([1, 0], None), ([1, 0], (5, 5, 40, 40)), ([1, 0], None),
    ]


def test_live_preview_freezes_on_drag_and_resumes_after_reset(monkeypatch):
    frames = [(np.full((60, 60, 3), i, np.uint8), object()) for i in range(4)]
    latest = frames[0]
    displayed = []
    mouse = Mock()
    for name in ('namedWindow', 'destroyWindow'):
        monkeypatch.setattr(cv2, name, Mock())
    monkeypatch.setattr(cv2, 'setMouseCallback', mouse)
    monkeypatch.setattr(cv2, 'imshow', lambda _, image: displayed.append(int(image[-1, -1, 0])))
    monkeypatch.setattr(cv2, 'getWindowProperty', lambda *_: 1)

    def events():
        nonlocal latest
        latest = frames[1]
        yield -1
        callback = mouse.call_args.args[1]
        callback(cv2.EVENT_LBUTTONDOWN, 15, 15, None, None)
        latest = frames[2]
        yield -1
        callback(cv2.EVENT_LBUTTONUP, 30, 30, None, None)
        yield -1
        latest = frames[3]
        yield ord('r')
        yield ord('q')

    event_loop = events()
    monkeypatch.setattr(cv2, 'waitKey', lambda _: next(event_loop))
    segment = Mock(return_value=np.zeros((60, 60), dtype=np.float32))
    assert select_interactive_mask(
        frames[0], segment, lambda: True, latest_frame=lambda: latest
    ) is None
    assert segment.call_count == 1
    assert segment.call_args.args[0] is frames[1]
    assert displayed[0] == 0 and 1 in displayed and 2 not in displayed and displayed[-1] == 3
