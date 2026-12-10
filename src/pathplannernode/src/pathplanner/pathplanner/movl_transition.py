"""Construct a two-object MoveL route with a lifted, clearance-plane transfer."""

from dataclasses import dataclass
import math

import numpy as np

from .movl_check import Pose, vector


@dataclass(frozen=True)
class RouteTarget:
    pose: Pose
    phase: str
    label: str


def minimum_probe_projection(start, end, offset, direction):
    """Minimum projected TCP offset over the shortest SDK-tool rotation."""
    rotation = (start.inv() * end).as_rotvec()
    angle = np.linalg.norm(rotation)
    up = start.inv().apply(direction)
    if angle < 1e-12:
        return float(up @ offset)
    axis = rotation / angle
    parallel = axis * (axis @ offset)
    center = up @ parallel
    cosine = up @ (offset - parallel)
    sine = up @ np.cross(axis, offset)
    candidates = [0., angle]
    minimum_angle = (math.atan2(sine, cosine) + math.pi) % (2 * math.pi)
    if minimum_angle < angle:
        candidates.append(minimum_angle)
    return float(min(center + cosine * math.cos(t) + sine * math.sin(t) for t in candidates))


def build_transition(objects, source_id, target_id, tool_to_scan, *,
                     up, lift_m, clearance_m, obstacle_top_m=None):
    """Return the full route from object A through transfer to object B."""
    ids = [row[0] for row in objects]
    if source_id == target_id or ids.count(source_id) != 1 or ids.count(target_id) != 1:
        raise ValueError('转场需要两个不同且唯一的物体编号')
    paths = {obj_id: targets for obj_id, targets, _ in objects}
    source, target = paths[source_id], paths[target_id]
    if not source or not target:
        raise ValueError('两个物体都必须有扫描路径')
    if any(not math.isfinite(value) or value <= 0 for value in (lift_m, clearance_m)):
        raise ValueError('退刀距离和间隙必须为正的有限数值')

    direction = vector(up, 3, '转场抬升方向')
    magnitude = np.linalg.norm(direction)
    if not math.isfinite(magnitude) or magnitude < 1e-12:
        raise ValueError('转场抬升方向不能为零')
    direction = direction / magnitude

    last_a, first_b = source[-1], target[0]
    a_scan = last_a.compose(tool_to_scan)
    b_scan = first_b.compose(tool_to_scan)
    normal_a, normal_b = [pose.rotation.apply([0., 0., 1.]) for pose in (a_scan, b_scan)]
    a_retract = Pose(last_a.position + lift_m * normal_a, last_a.rotation)
    b_standoff = Pose(first_b.position + lift_m * normal_b, first_b.rotation)

    scene_top = max(
        float(pose.compose(tool_to_scan).position @ direction)
        for _, poses, _ in objects for pose in poses
    )
    if obstacle_top_m is not None:
        if not math.isfinite(obstacle_top_m):
            raise ValueError('障碍物最高投影必须为有限数值')
        scene_top = max(scene_top, obstacle_top_m)
    required_probe_height = scene_top + clearance_m
    # MoveL interpolates the SDK tool pose. The displaced probe tip may sweep an arc
    # even when the SDK tool origin is fixed during reorientation.
    min_offset = minimum_probe_projection(last_a.rotation, first_b.rotation,
                                          tool_to_scan.position, direction)
    tool_height = max(required_probe_height - min_offset,
                      float(a_retract.position @ direction), float(b_standoff.position @ direction))

    def at_height(pose):
        return pose.position + direction * (tool_height - pose.position @ direction)

    b_high = at_height(b_standoff)
    route = [RouteTarget(pose, 'scan', f'#{source_id}:{index}')
             for index, pose in enumerate(source, 1)]
    route.extend((
        RouteTarget(a_retract, 'transition', 'retract'),
        RouteTarget(Pose(at_height(a_retract), last_a.rotation), 'transition', 'rise'),
        RouteTarget(Pose(b_high, last_a.rotation), 'transition', 'traverse'),
        RouteTarget(Pose(b_high, first_b.rotation), 'transition', 'reorient'),
        RouteTarget(b_standoff, 'transition', 'descend'),
        RouteTarget(first_b, 'transition', f'approach #{target_id}:1'),
    ))
    route.extend(RouteTarget(pose, 'scan', f'#{target_id}:{index}')
                 for index, pose in enumerate(target[1:], 2))
    metadata = {
        'from_object': source_id, 'to_object': target_id,
        'up_direction': direction.tolist(), 'lift_m': lift_m, 'clearance_m': clearance_m,
        'scene_top_projection_m': scene_top, 'tool_cruise_projection_m': float(tool_height),
        'probe_cruise_min_projection_m': float(tool_height + min_offset),
    }
    return route, metadata


def build_batch_route(objects, tool_to_scan, *, up, lift_m, clearance_m, obstacle_top_m=None):
    """Join saved scans in selection order, adding each scan exactly once."""
    ids = [index for index, _, _ in objects]
    if len(ids) < 2 or len(set(ids)) != len(ids):
        raise ValueError('批量执行需要至少两个不同的物体')
    if any(not poses or error for _, poses, error in objects):
        raise ValueError('批量中存在没有有效路径的物体')
    route, transfers = [], []
    for first, second in zip(ids, ids[1:]):
        pair_route, transfer = build_transition(
            objects, first, second, tool_to_scan, up=up, lift_m=lift_m,
            clearance_m=clearance_m, obstacle_top_m=obstacle_top_m,
        )
        if route:
            # The prior pair already ended with the first scan of this pair.
            start = next(i for i, step in enumerate(pair_route) if step.phase == 'transition')
            pair_route = pair_route[start:]
        route.extend(pair_route)
        transfers.append(transfer)
    return route, transfers
