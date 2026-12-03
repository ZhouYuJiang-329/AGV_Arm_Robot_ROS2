import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from pathplanner.movl_check import Limits, Pose, segment_samples
from pathplanner.movl_transition import build_batch_route, build_transition, minimum_probe_projection


def test_rotate_at_clearance_plane_even_with_displaced_probe_tip():
    tool_to_probe = Pose(np.array([0.12, 0., 0.]), Rotation.identity())
    facing_a = Rotation.from_euler('y', 30, degrees=True)
    facing_b = Rotation.from_euler('y', 150, degrees=True)
    up = np.array([0., 0., 1.])
    assert minimum_probe_projection(facing_a, facing_b, tool_to_probe.position, up) == pytest.approx(-0.12)
    a = Pose(np.array([0.3, 0., 0.2]), facing_a)
    b = Pose(np.array([0.45, 0., 0.24]), facing_b)
    obstacle = Pose(np.array([0.35, 0., 0.29]), Rotation.identity())
    route, metadata = build_transition(
        [(1, [a], None), (2, [b, b], None), (3, [obstacle], None)], 1, 2, tool_to_probe,
        up=up, lift_m=0.06, clearance_m=0.04, obstacle_top_m=0.31,
    )
    assert [step.label for step in route] == [
        '#1:1', 'retract', 'rise', 'traverse', 'reorient', 'descend', 'approach #2:1', '#2:2',
    ]
    assert metadata['scene_top_projection_m'] == 0.31
    assert np.allclose(route[1].pose.position - a.position, 0.06 * facing_a.apply(up))
    assert np.allclose(route[5].pose.position - b.position, 0.06 * facing_b.apply(up))
    assert np.allclose(route[3].pose.position, route[4].pose.position)
    for first, second in ((route[2], route[3]), (route[3], route[4])):
        for _, sample in segment_samples(first.pose, second.pose, Limits()):
            assert sample.compose(tool_to_probe).position[2] >= 0.35 - 1e-12


def test_invalid_pair_and_empty_path_are_rejected():
    identity = Pose(np.zeros(3), Rotation.identity())
    args = dict(up=[0, 0, 1], lift_m=0.06, clearance_m=0.04)
    with pytest.raises(ValueError, match='不同'):
        build_transition([(1, [identity], None)], 1, 1, identity, **args)
    with pytest.raises(ValueError, match='有扫描路径'):
        build_transition([(1, [], None), (2, [identity], None)], 1, 2, identity, **args)


def test_batch_scans_three_objects_once_in_selection_order():
    probe = Pose(np.zeros(3), Rotation.identity())
    objects = [(index, [Pose(np.array([x, index / 10., 0.]), Rotation.identity())
                        for x in (0.1, 0.2)], None) for index in (3, 1, 2)]
    route, transfers = build_batch_route(objects, probe, up=[0, 0, 1],
                                         lift_m=.06, clearance_m=.04)
    assert [(item['from_object'], item['to_object']) for item in transfers] == [(3, 1), (1, 2)]
    assert [step.label for step in route if '#' in step.label] == [
        '#3:1', '#3:2', 'approach #1:1', '#1:2', 'approach #2:1', '#2:2',
    ]
    assert len([step for step in route if step.phase == 'transition']) == 12
