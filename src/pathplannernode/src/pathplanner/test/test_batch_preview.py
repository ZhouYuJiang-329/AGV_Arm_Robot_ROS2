import json
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Point, Pose, Quaternion, TransformStamped
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from std_msgs.msg import Header
from tf2_ros import Buffer
from visualization_msgs.msg import Marker

from pathplanner.movl_check import BASE_LINK, Pose as PlannerPose
from pathplanner.path_optimization import PathOptimizer
from pathplanner.sam_segmentation import SelectedObject, select_interactive_mask
from pathplanner.scan_settings import ScanSettings
from pathplanner_ros.batch_execution import check_batch_route, confirm_route, find_scan_bypass
from pathplanner_ros.batch_preview import build_batch_markers, save_batch_preview
from pathplanner_ros.movl_check_cli import report_markers
from pathplanner_ros.operator_batch import object_boundaries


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


def test_frozen_preview_uses_tf_available_to_late_rviz(tmp_path):
    frozen = Header(frame_id=BASE_LINK, stamp=TimeMsg(sec=100))
    tf_buffer = Buffer()
    transform = TransformStamped()
    transform.header = Header(frame_id='base_link', stamp=TimeMsg(sec=140))
    transform.child_frame_id = BASE_LINK
    transform.transform.rotation.w = 1.0
    tf_buffer.set_transform(transform, 'test')
    assert not tf_buffer.can_transform('base_link', BASE_LINK, Time.from_msg(frozen.stamp))

    selected = SelectedObject(1, [], [], None, np.ones((8, 8), np.float32), {})
    results = [(selected, [Pose(orientation=Quaternion(w=1.0))], None)]
    markers = build_batch_markers(frozen, results).markers
    assert markers[0].action == Marker.DELETEALL
    for marker in markers:
        assert marker.header.frame_id == BASE_LINK
        assert tf_buffer.can_transform('base_link', BASE_LINK, Time.from_msg(marker.header.stamp))

    output = save_batch_preview(frozen, results, None, root=tmp_path)
    summary = json.loads((output / 'summary.json').read_text())
    assert summary['stamp'] == {'sec': 100, 'nanosec': 0}


def test_preview_connects_consecutive_scan_tcp_endpoints():
    model = SimpleNamespace(
        scan_to_tool=PlannerPose(np.array([0., 0., -.05]), Rotation.identity()))
    header = Header(frame_id=BASE_LINK)
    results = []
    for object_id, x in ((3, 0.), (1, .2), (2, .4)):
        selected = SimpleNamespace(object_id=object_id)
        poses = [Pose(position=Point(x=x + offset), orientation=Quaternion(w=1.0))
                 for offset in (0., .02)]
        results.append((selected, poses, None))

    settings = ScanSettings(transfer_lift_mm=90., transfer_clearance_mm=65.)
    markers = build_batch_markers(header, results, model=model, settings=settings).markers
    transfers = [marker for marker in markers if marker.ns == 'batch_unchecked_transfers']
    assert len(transfers) == 2
    for transfer, source, target in zip(transfers, results, results[1:]):
        start, end = source[1][-1].position, target[1][0].position
        assert np.isclose(transfer.points[0].x, start.x)
        assert np.isclose(transfer.points[-1].x, end.x)
        assert np.isclose(transfer.points[0].z, start.z)
        assert np.isclose(transfer.points[-1].z, end.z)
        assert max(point.z for point in transfer.points) >= .09


def test_scan_settings_allow_different_interpolation_counts_for_alternating_segments():
    points, samples = PathOptimizer().interpolate_scan_points(
        [(0, 0), (0, 10), (10, 10)], points_per_segment=2, alternate_points=4)
    assert len(points) == 8
    assert [sum(sample['orig_idx'] == index and not sample['is_original'] for sample in samples)
            for index in (0, 1)] == [2, 4]


@pytest.mark.parametrize('can_lift', [True, False])
def test_scan_gap_is_rechecked_before_it_can_execute(can_lift):
    class Model:
        lower, upper = np.full(6, -3.), np.full(6, 3.)
        scan_to_tool = PlannerPose(np.zeros(3), Rotation.identity())

        def forward(self, joints):
            return PlannerPose(joints[:3], Rotation.identity())

        def solve(self, pose, seed):
            x, y, z = pose.position
            if (.019 < x < .021 and z < .035) or (not can_lift and z > .015):
                return None, -5
            return np.array([x, y, z, 0., 0., 0.]), 0

        def singularity_ratio(self, joints):
            return 1.

    selected = SimpleNamespace(object_id=3)
    poses = [Pose(position=Point(x=float(i) / 100), orientation=Quaternion(w=1.0))
             for i in range(6)]
    results = [(selected, poses, None)]
    model, initial = Model(), np.zeros(6)
    original, _ = check_batch_route(model, results, initial, allow_single=True)
    group = original['objects'][0]
    failure = next(segment for segment in group['segments'] if segment['status'] == 'failed')
    assert failure['to_label'] == '#3:3'

    repaired = find_scan_bypass(model, results, initial, failure, keep_running=lambda: True)
    if not can_lift:
        assert repaired is None
        return
    report, message = repaired
    gap = report['skipped_regions'][0]
    assert (gap['from_label'], gap['to_label']) == ('#3:2', '#3:4')
    assert (gap['first_point'], gap['last_point']) == (3, 3)
    assert report['objects'][0]['status'] == 'pass'
    assert len(message.poses) == len(original['objects'][0]['segments']) + 4
    assert object_boundaries(report) == {3: len(message.poses)}
    segments = report['objects'][0]['segments']
    assert sum(segment['phase'] == 'bypass' for segment in segments) == 6
    assert all(segment['to_label'] != '#3:3' for segment in segments)
    assert all(segment['status'] == 'pass' for segment in segments)
    markers = report_markers(report['objects'], skipped_regions=[gap]).markers
    assert any(marker.text == 'Skipped #3:3-3' for marker in markers)

    rechecked, _ = check_batch_route(model, results, initial, allow_single=True, scan_gap=gap)
    assert rechecked['objects'] == report['objects']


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
