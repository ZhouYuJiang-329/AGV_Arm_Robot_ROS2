from copy import deepcopy

import numpy as np
import pytest

from pathplanner.movl_check import BASE_LINK, JOINT_NAMES, TOOL_LINK
from pathplanner_ros.movl_publish import load_checked_route, verify_start


def report():
    def pose(x, quaternion):
        return {'position_m': [x, 0.2, 0.3], 'quaternion_xyzw': quaternion}

    initial = pose(0.1, [0, 0, 0, 1])
    a = pose(0.2, [0, 0, 0, 1])
    lift = pose(0.3, [0, 0, 0, -1])
    b = pose(0.4, [0, 0, 1, 0])
    segments = []
    for i, (start, goal, phase, label) in enumerate([
        (initial, a, 'scan', '#1:1'),
        (a, lift, 'transition', 'retract'),
        (lift, b, 'scan', '#2:1'),
    ], 1):
        segments.append(dict(from_point=i - 1 or 'start', to_point=i, phase=phase,
                             to_label=label, status='pass', samples_checked=1,
                             start_pose=start, target_pose=goal))
    return dict(frame_id=BASE_LINK, pose_link=TOOL_LINK, joint_names=list(JOINT_NAMES),
                start_joints_rad=[0.] * 6, transition={'from_object': 1, 'to_object': 2},
                objects=[dict(object_id='1->2', status='pass', segments=segments)])


def test_publishes_goals_in_order_and_excludes_seed_pose():
    data = report()
    data['objects'][0]['segments'][1]['start_pose']['quaternion_xyzw'] = [0, 0, 0, -1]
    message, seed, warnings = load_checked_route(data)
    assert message.header.frame_id == BASE_LINK
    assert [pose.position.x for pose in message.poses] == [0.2, 0.3, 0.4]
    assert message.poses[-1].orientation.z == 1.
    assert warnings == []
    assert np.array_equal(seed, np.zeros(6))


def test_rejects_unchecked_or_discontinuous_route():
    data = report()
    unchecked = deepcopy(data)
    unchecked['objects'][0]['segments'][1]['status'] = 'unchecked'
    with pytest.raises(ValueError, match='未通过'):
        load_checked_route(unchecked)
    data['objects'][0]['segments'][1]['start_pose'] = {
        'position_m': [3., 0.2, 0.3], 'quaternion_xyzw': [0, 0, 0, 1]
    }
    with pytest.raises(ValueError, match='不连续'):
        load_checked_route(data)


def test_rejects_live_joint_angles_different_from_the_checked_seed():
    verify_start(np.zeros(6), [0., 0., 0., 0.01, 0., 0.], tolerance_deg=1.)
    with pytest.raises(ValueError, match='arm2_joint4'):
        verify_start(np.zeros(6), [0., 0., 0., 0.025, 0., 0.], tolerance_deg=1.)
