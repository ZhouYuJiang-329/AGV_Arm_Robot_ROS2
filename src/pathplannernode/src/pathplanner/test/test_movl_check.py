import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from pathplanner.movl_check import (
    BASE_LINK, Limits, Pose, check_objects, load_objects, segment_samples,
)


def pose(x):
    return Pose(np.array([x, 0., 0.]), Rotation.identity())


class FixtureArm:
    lower = np.full(6, -3.)
    upper = np.full(6, 3.)
    scan_to_tool = pose(-0.25)

    def forward(self, joints):
        return pose(joints[0])

    def solve(self, target, seed):
        x = target.position[0]
        if 0.49 < x < 0.51:
            return None, -5
        joints = seed.copy()
        joints[0] = x
        return joints, 0

    def singularity_ratio(self, joints):
        return 0.1


def test_move_l_checks_midpoints_and_keeps_other_objects_independent():
    objects = [(1, [pose(1.), pose(1.1)], None), (2, [pose(-0.2)], None)]
    reports = check_objects(FixtureArm(), objects, np.zeros(6),
                            Limits(step_m=0.25, jump_rad=0.3))
    failed, unchecked = reports[0]['segments']
    assert (failed['from_point'], failed['to_point']) == ('start', 1)
    assert failed['issues'] == [{
        'code': 'ik_failed', 'fraction': 0.5, 'position_m': [0.5, 0., 0.],
        'solver_status': -5,
    }]
    assert unchecked['status'] == 'unchecked'
    assert reports[1]['status'] == 'pass'
    assert reports[1]['segments'][0]['start_pose']['position_m'] == [0., 0., 0.]


def test_targets_apply_scan_offset_once_and_require_camera_transform():
    target = pose(1.).as_json()
    data = {'frame_id': BASE_LINK, 'objects': [
        {'object_id': 1, 'scan_poses': [target]},
        {'object_id': 2, 'sdk_poses': [[1., 0., 0., 0., 0., 0.]]},
    ]}
    first, second = load_objects(data, FixtureArm())
    assert first[1][0].position[0] == 0.75
    assert second[1][0].position[0] == 1.0
    data['frame_id'] = 'camera_color_frame'
    with pytest.raises(ValueError, match='--camera-transform'):
        load_objects(data, FixtureArm())
    result = load_objects(data, FixtureArm(), camera_transform=pose(2.), object_id=1)
    assert result[0][1][0].position[0] == 2.75


def test_in_place_rotation_is_sampled_on_the_shortest_arc():
    target = Pose(np.zeros(3), Rotation.from_euler('z', -60, degrees=True))
    samples = list(segment_samples(pose(0.), target, Limits(step_rad=np.deg2rad(20.1))))
    assert len(samples) == 3
    assert samples[0][1].rotation.as_euler('xyz', degrees=True)[2] == pytest.approx(-20.)
    assert samples[-1][0] == 1.


def test_checks_joint_jump_and_reports_near_limit_as_warning():
    start = np.array([2.8, 0., 0., 0., 0., 0.])
    targets = [(1, [pose(2.95)], None), (2, [pose(2.5)], None)]
    warning, failed = check_objects(FixtureArm(), targets, start,
                                    Limits(step_m=0.31, jump_rad=0.25, margin_rad=0.08))
    assert warning['status'] == 'warning'
    limit_issue = warning['segments'][0]['issues'][0]
    assert limit_issue['code'] == 'near_joint_limit'
    assert limit_issue['joint'] == 'arm2_joint1'
    assert limit_issue['margin_rad'] == pytest.approx(0.05)
    assert failed['status'] == 'failed'
    jump_issue = failed['segments'][0]['issues'][0]
    assert jump_issue['code'] == 'joint_jump'
    assert jump_issue['delta_rad'] == pytest.approx(0.3)


def test_collision_callback_stops_continuous_route_and_reports_contacts():
    def scene(joints):
        if joints[0] >= 0.2:
            return {'contacts': [['arm2_tool_link', 'fixture']]}
        return None

    [obj] = check_objects(FixtureArm(), [(1, [pose(0.3), pose(0.4)], None)], np.zeros(6),
                          Limits(step_m=0.051), state_validator=scene)
    assert [seg['status'] for seg in obj['segments']] == ['failed', 'unchecked']
    [issue] = obj['segments'][0]['issues']
    assert issue['code'] == 'scene_state_invalid'
    assert issue['contacts'] == [['arm2_tool_link', 'fixture']]
