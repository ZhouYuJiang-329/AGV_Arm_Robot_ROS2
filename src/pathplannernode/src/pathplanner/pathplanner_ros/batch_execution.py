"""Prepare and review an explicitly selected batch before publishing its route."""

from dataclasses import asdict
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import cv2
import numpy as np
import xacro
from geometry_msgs.msg import PoseArray

from pathplanner.movl_check import Arm2Kinematics, BASE_LINK, JOINT_NAMES, Limits, Pose, TOOL_LINK, check_objects
from pathplanner.movl_transition import RouteTarget, build_batch_route
from .movl_publish import pose_message


FEEDBACK_TOPIC = '/arm2_manual/joint_states'
PREVIEW_TOPIC = '/path_planner/batch_execution_preview'


def load_model():
    urdf = Path(get_package_share_directory('agv_description')) / 'urdf/agv_robot.urdf.xacro'
    return Arm2Kinematics(xacro.process_file(str(urdf)).toxml())


def joint_positions(message):
    ordered = dict(zip(message.name, message.position))
    if any(name not in ordered for name in JOINT_NAMES):
        return None
    positions = np.array([ordered[name] for name in JOINT_NAMES])
    return positions if np.isfinite(positions).all() else None


def check_batch_route(model, results, initial, *, allow_single=False, obstacle_top_m=None):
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
            objects, model.scan_to_tool.inverse(), up=[0., 0., 1.], lift_m=.06, clearance_m=.04,
            obstacle_top_m=obstacle_top_m,
        )
    order = [object_id for object_id, _, _ in objects]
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
    message = PoseArray(poses=[pose_message(step.pose) for step in route])
    message.header.frame_id = BASE_LINK
    return report, message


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
