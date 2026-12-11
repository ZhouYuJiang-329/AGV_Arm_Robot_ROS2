"""RViz markers and per-object artifacts for a frozen RGB-D batch."""

import json
from pathlib import Path
from tempfile import mkdtemp

import cv2
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray

from pathplanner.movl_check import Limits, segment_samples
from pathplanner.sam_segmentation import object_color
from pathplanner.scan_settings import ScanSettings
from .batch_execution import build_scan_route


def build_batch_markers(header, results, *, model=None, settings=ScanSettings()):
    """Replace the previous preview with one independent route per successful object."""
    # The points are already in their preview frame. Let RViz use the latest TF
    # even when it opens after the frozen image timestamp has aged out of its buffer.
    marker_header = Header(frame_id=header.frame_id)
    markers = [Marker(header=marker_header, action=Marker.DELETEALL)]
    for selected, poses, _ in results:
        if not poses:
            continue
        object_id = selected.object_id
        blue, green, red = object_color(object_id)
        color = ColorRGBA(r=red / 255, g=green / 255, b=blue / 255, a=1.0)
        points = [pose.position for pose in poses]
        for namespace, marker_type, size in (
            ('batch_paths', Marker.LINE_STRIP, 0.003),
            ('batch_samples', Marker.POINTS, 0.006),
        ):
            marker = Marker(header=marker_header, ns=namespace, id=object_id, type=marker_type,
                            color=color, points=points)
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = size
            markers.append(marker)
        first = points[0]
        label = Marker(header=marker_header, ns='batch_labels', id=object_id,
                       type=Marker.TEXT_VIEW_FACING, text=f'#{object_id}', color=color)
        label.pose.position = Point(x=first.x, y=first.y, z=first.z + 0.02)
        label.pose.orientation.w = 1.0
        label.scale.z = 0.026
        markers.append(label)
    if model is not None:
        markers.extend(transfer_markers(marker_header, model, results, settings))
    return MarkerArray(markers=markers)


def transfer_markers(header, model, results, settings):
    """Draw the probe TCP during each geometric transfer in selection order."""
    route, _ = build_scan_route(model, results, settings=settings)
    tool_to_scan = model.scan_to_tool.inverse()
    limits = Limits()
    color = ColorRGBA(r=0.9, g=0.3, b=1.0, a=1.0)
    markers = []
    for previous, step in zip(route, route[1:]):
        if step.phase != 'transition':
            continue
        if step.label == 'retract':
            marker = Marker(header=header, ns='batch_unchecked_transfers', id=len(markers) + 1,
                            type=Marker.LINE_STRIP, color=color)
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.005
            start = previous.pose.compose(tool_to_scan).position
            marker.points.append(Point(x=float(start[0]), y=float(start[1]), z=float(start[2])))
            markers.append(marker)
        for _, pose in segment_samples(previous.pose, step.pose, limits):
            x, y, z = pose.compose(tool_to_scan).position
            markers[-1].points.append(Point(x=float(x), y=float(y), z=float(z)))
    return markers


def save_batch_preview(header, results, camera_to_base, *, root=None):
    root = Path(root) if root else Path.home() / 'pathplanner_result' / 'batches'
    root.mkdir(parents=True, exist_ok=True)
    output = Path(mkdtemp(prefix=f'{header.stamp.sec}-{header.stamp.nanosec:09d}-', dir=root))
    transform = None
    if camera_to_base is not None:
        tf = camera_to_base.transform
        transform = {
            'source_frame': camera_to_base.child_frame_id,
            'target_frame': camera_to_base.header.frame_id,
            'translation_m': [tf.translation.x, tf.translation.y, tf.translation.z],
            'quaternion_xyzw': [tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w],
        }
    objects = []
    for selected, poses, error in results:
        mask_name = f'object_{selected.object_id}_mask.png'
        if not cv2.imwrite(str(output / mask_name), (selected.mask > 0.5).astype('uint8') * 255):
            raise OSError(f'无法保存掩码 {output / mask_name}')
        objects.append({
            'object_id': selected.object_id,
            'color_bgr': object_color(selected.object_id),
            'points_px': selected.points,
            'labels': selected.labels,
            'bbox_xyxy_px': selected.bbox,
            'mask': mask_name,
            'mask_quality': selected.quality,
            'error': error,
            'scan_poses': [
                {
                    'position_m': [p.position.x, p.position.y, p.position.z],
                    'quaternion_xyzw': [p.orientation.x, p.orientation.y, p.orientation.z,
                                        p.orientation.w],
                }
                for p in poses
            ],
        })
    summary = {
        'frame_id': header.frame_id,
        'stamp': {'sec': header.stamp.sec, 'nanosec': header.stamp.nanosec},
        'camera_to_base': transform,
        'objects': objects,
    }
    (output / 'summary.json').write_text(
        json.dumps(summary, ensure_ascii=False, indent=2) + '\n', encoding='utf-8'
    )
    return output
