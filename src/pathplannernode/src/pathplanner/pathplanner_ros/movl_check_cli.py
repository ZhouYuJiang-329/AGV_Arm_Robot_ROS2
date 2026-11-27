"""Read saved PathPlanner routes and report sampled arm2 MoveL feasibility."""

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
from tempfile import NamedTemporaryFile
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray
import xacro

from pathplanner.movl_check import (
    Arm2Kinematics, BASE_LINK, JOINT_NAMES, Limits, Pose, TOOL_LINK, check_objects, load_objects,
)


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError('需要大于零的有限数值')
    return number


def options():
    parser = argparse.ArgumentParser(description='离线检查 arm2 MoveL 直线采样，无运动指令')
    parser.add_argument('path', type=Path, help='批量规划 summary.json 或同格式 SDK 目标文件')
    parser.add_argument('--object-id', type=int, help='只检查这个物体')
    starts = parser.add_mutually_exclusive_group(required=True)
    starts.add_argument('--start-joints', type=float, nargs=6, metavar='RAD',
                        help='arm2_joint1–6 起始角度，弧度')
    starts.add_argument('--joint-states', nargs='?', const='/joint_states', metavar='TOPIC',
                        help='订阅一条完整的 arm2 关节反馈，默认 /joint_states')
    parser.add_argument('--joint-timeout', type=positive, default=5.0, metavar='SECONDS')
    parser.add_argument('--camera-transform', type=Path, help='相机坐标路径的采集时刻基座变换 JSON')
    parser.add_argument('--urdf', type=Path, help='替换默认 agv_description URDF 或 xacro')
    parser.add_argument('--step-mm', type=positive, default=5.0)
    parser.add_argument('--step-deg', type=positive, default=3.0)
    parser.add_argument('--jump-deg', type=positive, default=15.0)
    parser.add_argument('--limit-margin-deg', type=positive, default=5.0)
    parser.add_argument('--singularity-ratio', type=positive, default=0.002)
    parser.add_argument('--output', type=Path, help='报告路径，默认在输入旁写 movl_check.json')
    parser.add_argument('--rviz', action='store_true', help='保持发布 RViz 检查标记直到 Ctrl+C')
    return parser.parse_args()


def read_joint_states(node, topic, timeout):
    received = None

    def callback(message):
        nonlocal received
        joints = dict(zip(message.name, message.position))
        if all(name in joints and math.isfinite(joints[name]) for name in JOINT_NAMES):
            received = [joints[name] for name in JOINT_NAMES]

    sub = node.create_subscription(JointState, topic, callback, qos_profile_sensor_data)
    deadline = time.monotonic() + timeout
    try:
        while received is None and rclpy.ok():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise ValueError(f'{topic} 未收到完整的 arm2 关节反馈')
            rclpy.spin_once(node, timeout_sec=min(0.2, remaining))
    finally:
        node.destroy_subscription(sub)
    if received is None:
        raise ValueError('未收到 arm2 关节反馈')
    return received


def marker_point(values):
    return Point(x=values[0], y=values[1], z=values[2])


def report_markers(objects):
    header = Header(frame_id=BASE_LINK)
    colors = {
        'pass': ColorRGBA(r=0.15, g=0.85, b=0.30, a=1.0),
        'warning': ColorRGBA(r=1.0, g=0.75, b=0.0, a=1.0),
        'failed': ColorRGBA(r=1.0, g=0.15, b=0.16, a=1.0),
        'unchecked': ColorRGBA(r=0.55, g=0.55, b=0.55, a=0.8),
    }
    markers = [Marker(header=header, action=Marker.DELETEALL)]
    for group_index, obj in enumerate(objects, 1):
        for status, color in colors.items():
            segments = [seg for seg in obj['segments'] if seg['status'] == status]
            if not segments:
                continue
            line = Marker(header=header, ns=f'movl_{status}', id=group_index,
                          type=Marker.LINE_LIST, color=color)
            line.pose.orientation.w = 1.0
            line.scale.x = 0.004
            for seg in segments:
                line.points.extend(marker_point(seg[key]['position_m'])
                                   for key in ('start_pose', 'target_pose'))
            markers.append(line)

        failure = next((seg for seg in obj['segments'] if seg['status'] == 'failed'), None)
        if failure:
            point = marker_point(failure['issues'][-1]['position_m'])
            marker = Marker(header=header, ns='movl_failure_points', id=group_index,
                            type=Marker.SPHERE, color=colors['failed'])
            marker.pose.position = point
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = marker.scale.z = 0.018
            markers.append(marker)
            label = Marker(header=header, ns='movl_failure_labels', id=group_index,
                           type=Marker.TEXT_VIEW_FACING, color=colors['failed'])
            label.pose.position = Point(x=point.x, y=point.y, z=point.z + 0.035)
            label.pose.orientation.w = 1.0
            label.scale.z = 0.028
            label.text = f"#{obj['object_id']} {failure['from_point']}->{failure['to_point']}"
            markers.append(label)
    return MarkerArray(markers=markers)


def write_report(path, report):
    with NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
        try:
            json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False)
            stream.write('\n')
            stream.close()
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)


def main():
    args = options()
    node = None
    try:
        source = args.path.resolve()
        output = args.output.resolve() if args.output else source.with_name('movl_check.json')
        if source == output:
            raise ValueError('报告路径不能覆盖输入')
        data = json.loads(source.read_text(encoding='utf-8'))
        urdf = args.urdf or (Path(get_package_share_directory('agv_description'))
                            / 'urdf' / 'agv_robot.urdf.xacro')
        model_text = (xacro.process_file(str(urdf)).toxml() if urdf.suffix == '.xacro'
                      else urdf.read_text(encoding='utf-8'))
        model = Arm2Kinematics(model_text)
        transform = None
        if args.camera_transform:
            raw = json.loads(args.camera_transform.read_text(encoding='utf-8'))
            if raw['source_frame'] != 'camera_color_frame' or raw['target_frame'] != BASE_LINK:
                raise ValueError('相机变换的源坐标系或目标坐标系不匹配')
            transform = Pose.from_json(raw, position_key='translation_m')
        objects = load_objects(data, model, transform, args.object_id)
        if args.joint_states or args.rviz:
            rclpy.init(args=[])
            node = rclpy.create_node('movl_check')
        initial = (read_joint_states(node, args.joint_states, args.joint_timeout)
                   if args.joint_states else args.start_joints)

        limits = Limits(step_m=args.step_mm / 1000, step_rad=math.radians(args.step_deg),
                        jump_rad=math.radians(args.jump_deg), margin_rad=math.radians(args.limit_margin_deg),
                        singularity_ratio=args.singularity_ratio)
        groups = check_objects(model, objects, initial, limits)
        report = {
            'source': str(source), 'model': str(urdf), 'frame_id': BASE_LINK,
            'pose_link': TOOL_LINK, 'joint_names': JOINT_NAMES,
            'start_joints_rad': initial, 'start_joint_topic': args.joint_states,
            'camera_transform_override': transform.as_json() if transform else None,
            'limits': asdict(limits), 'objects': groups,
        }
        write_report(output, report)
        print(f'MoveL 检查报告: {output}')
        for obj in groups:
            print(f"物体 #{obj['object_id']}: {obj['status']}，共 {len(obj['segments'])} 段")
            for seg in obj['segments']:
                if seg['issues']:
                    issues = ', '.join(issue['code'] for issue in seg['issues'])
                    print(f"  {seg['from_point']} → {seg['to_point']}: {issues}")
        result = 2 if any(obj['status'] in ('failed', 'no_path') for obj in groups) else 0
        if args.rviz:
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            publisher = node.create_publisher(MarkerArray, '/path_planner/movl_check', qos)
            publisher.publish(report_markers(groups))
            print('RViz MarkerArray: /path_planner/movl_check，Ctrl+C 结束预览', flush=True)
            try:
                rclpy.spin(node)
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
        return result
    except (KeyError, TypeError, ValueError, OSError, ET.ParseError, xacro.XacroException) as exc:
        print(f'MoveL 检查无法开始: {exc}')
        return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    finally:
        if node is not None:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
