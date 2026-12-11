"""Prepare and review an explicitly selected batch before publishing its route."""

from dataclasses import asdict
from pathlib import Path
import re

from ament_index_python.packages import get_package_share_directory
import cv2
import numpy as np
import xacro
from geometry_msgs.msg import PoseArray

from pathplanner.movl_check import Arm2Kinematics, BASE_LINK, JOINT_NAMES, Limits, Pose, TOOL_LINK, check_objects
from pathplanner.movl_transition import RouteTarget, build_batch_route, build_transition
from pathplanner.scan_settings import ScanSettings
from .movl_publish import pose_message


FEEDBACK_TOPIC = '/arm2_manual/joint_states'
PREVIEW_TOPIC = '/path_planner/batch_execution_preview'
SHARED_PATH_TOPIC = '/arm2_path/execute_checked'


def load_model():
    urdf = Path(get_package_share_directory('agv_description')) / 'urdf/agv_robot.urdf.xacro'
    return Arm2Kinematics(xacro.process_file(str(urdf)).toxml())


def joint_positions(message):
    ordered = dict(zip(message.name, message.position))
    if any(name not in ordered for name in JOINT_NAMES):
        return None
    positions = np.array([ordered[name] for name in JOINT_NAMES])
    return positions if np.isfinite(positions).all() else None


def build_scan_route(model, results, *, allow_single=False, obstacle_top_m=None,
                     settings=ScanSettings()):
    objects = []
    for selected, poses, error in results:
        tool_poses = [
            Pose.from_json({
                'position_m': [pose.position.x, pose.position.y, pose.position.z],
                'quaternion_xyzw': [pose.orientation.x, pose.orientation.y,
                                    pose.orientation.z, pose.orientation.w],
            }).compose(model.scan_to_tool)
            for pose in poses
        ]
        objects.append((selected.object_id, tool_poses, error))
    if allow_single and len(objects) == 1 and objects[0][1] and not objects[0][2]:
        object_id, poses, _ = objects[0]
        route = [RouteTarget(pose, 'scan', f'#{object_id}:{number}')
                 for number, pose in enumerate(poses, 1)]
        transfers = []
    else:
        route, transfers = build_batch_route(
            objects, model.scan_to_tool.inverse(), obstacle_top_m=obstacle_top_m,
            **settings.transfer_options(),
        )
    return route, transfers


def check_batch_route(model, results, initial, *, allow_single=False, obstacle_top_m=None,
                      scan_gap=None, settings=ScanSettings()):
    route, transfers = build_scan_route(model, results, allow_single=allow_single,
                                        obstacle_top_m=obstacle_top_m, settings=settings)
    order = [selected.object_id for selected, _, _ in results]
    skipped = []
    if scan_gap is not None and scan_gap['object_id'] in order:
        route, gap = bypass_scan_gap(model, route, scan_gap['from_label'], scan_gap['to_label'],
                                    obstacle_top_m, settings=settings)
        skipped.append(gap)
    return check_route_targets(model, route, order, transfers, initial, skipped)


def check_route_targets(model, route, order, transfers, initial, skipped):
    limits = Limits()
    groups = check_objects(model, [('->'.join(map(str, order)),
                                   [step.pose for step in route], None)], initial, limits)
    previous = 'start'
    for segment, step in zip(groups[0]['segments'], route):
        segment.update(phase=step.phase, from_label=previous, to_label=step.label)
        previous = step.label
    report = {
        'frame_id': BASE_LINK, 'pose_link': TOOL_LINK,
        'joint_names': list(JOINT_NAMES), 'start_joints_rad': initial.tolist(),
        'object_order': order, 'transitions': transfers, 'limits': asdict(limits),
        'objects': groups,
    }
    if skipped:
        report['skipped_regions'] = skipped
    message = PoseArray(poses=[pose_message(step.pose) for step in route])
    message.header.frame_id = BASE_LINK
    return report, message


def repairable_scan_segment(segment, results):
    if segment['phase'] != 'scan':
        return False
    start = re.fullmatch(r'#(\d+):(\d+)', segment['from_label'])
    end = re.fullmatch(r'#(\d+):(\d+)', segment['to_label'])
    if not start or not end:
        return False
    object_id, start_point = map(int, start.groups())
    target_id, failed_point = map(int, end.groups())
    return (object_id == target_id and start_point >= 2 and failed_point == start_point + 1
            and any(selected.object_id == object_id and failed_point < len(poses) - 1
                    for selected, poses, _ in results))


def bypass_scan_gap(model, route, from_label, to_label, obstacle_top_m, *, settings=ScanSettings()):
    left = next(i for i, step in enumerate(route) if step.label == from_label)
    right = next(i for i, step in enumerate(route) if step.label == to_label)
    source, target = route[left], route[right]
    skipped = route[left + 1:right]
    tool_to_scan = model.scan_to_tool.inverse()
    scene_top = max(step.pose.compose(tool_to_scan).position[2] for step in route
                    if step.phase == 'scan' or step.label.startswith('approach #'))
    if obstacle_top_m is not None:
        scene_top = max(scene_top, obstacle_top_m)
    detour, _ = build_transition(
        [(1, [source.pose], None), (2, [target.pose], None)], 1, 2, tool_to_scan,
        obstacle_top_m=scene_top, **settings.transfer_options(),
    )
    bypass = [RouteTarget(step.pose, 'bypass', f'bypass {step.label}') for step in detour[1:-1]]
    bypass.append(RouteTarget(target.pose, 'bypass', target.label))
    object_id = int(from_label.split(':')[0][1:])
    gap = {
        'object_id': object_id,
        'from_label': from_label, 'to_label': to_label,
        'first_point': int(skipped[0].label.split(':')[1]),
        'last_point': int(skipped[-1].label.split(':')[1]),
        'positions_m': [step.pose.position.tolist() for step in route[left:right + 1]],
    }
    return route[:left + 1] + bypass + route[right + 1:], gap


def find_scan_bypass(model, results, initial, failure, *, keep_running, settings=ScanSettings()):
    if not repairable_scan_segment(failure, results):
        raise ValueError('失败位置前后没有可保留的扫描段')
    route, transfers = build_scan_route(model, results, allow_single=True, settings=settings)
    order = [selected.object_id for selected, _, _ in results]
    object_prefix = failure['to_label'].split(':')[0] + ':'
    failed_index = next(i for i, step in enumerate(route) if step.label == failure['to_label'])
    last_index = max(i for i, step in enumerate(route) if step.label.startswith(object_prefix))
    max_skip = last_index - failed_index - 1
    # Try nearby points first, then look farther along the same scan for a place to rejoin.
    offsets = list(range(1, min(6, max_skip) + 1))
    while offsets[-1] < max_skip:
        offset = offsets[-1]
        offsets.append(min(max_skip, offset + max(1, offset // 2)))
    candidates = []
    for retreat in range(3):
        left = failed_index - 1 - retreat
        if not route[left].label.startswith(object_prefix) or route[left].label.endswith(':1'):
            break
        candidates.extend((offset + retreat, left, failed_index + offset) for offset in offsets)

    def check_candidate(left, right):
        candidate, gap = bypass_scan_gap(model, route, route[left].label, route[right].label, None,
                                         settings=settings)
        report, message = check_route_targets(model, candidate, order, transfers, initial, [gap])
        if report['objects'][0]['status'] in ('pass', 'warning'):
            return report, message
        return None

    for _, left, right in sorted(candidates, key=lambda candidate: (candidate[0], -candidate[1])):
        if not keep_running():
            return None
        checked = check_candidate(left, right)
        if checked is None:
            continue
        # Refine the gap between the last rejected candidate at this anchor and
        # the first passing one, so a coarse search step does not omit extra points.
        offset = right - failed_index
        previous = offsets[offsets.index(offset) - 1] if offset > 1 else 0
        for nearer in range(previous + 1, offset):
            if not keep_running():
                return None
            shorter = check_candidate(left, failed_index + nearer)
            if shorter is not None:
                return shorter
        return checked
    return None


def confirm_route(image, report, point_count, keep_running):
    """Let the operator explicitly release one immutable route from the preview."""
    window = 'PathPlanner - Send batch route'
    canvas = image.copy()
    cv2.rectangle(canvas, (0, 0), (canvas.shape[1], 84), (25, 32, 38), -1)
    color = (230, 239, 246)
    order = ' -> '.join(str(number) for number in report['object_order'])
    status = report['objects'][0]['status']
    for y, text in enumerate((
        f'Objects: {order}  |  {point_count} MoveL goals  |  IK: {status}',
        'Review the full route in RViz. X sends once to the robot.',
        'Esc cancels. Enter does not send.',
    ), 1):
        cv2.putText(canvas, text, (8, y * 24), cv2.FONT_HERSHEY_SIMPLEX,
                    .49, color, 1, cv2.LINE_AA)
    cv2.imshow(window, canvas)
    try:
        while keep_running():
            key = cv2.waitKey(50) & 0xff
            if not keep_running() or key in (27, ord('q'), ord('Q')):
                break
            try:
                if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                    break
            except cv2.error:
                break
            if key in (ord('x'), ord('X')):
                return True
    finally:
        try:
            cv2.destroyWindow(window)
        except cv2.error:
            pass
    return False
