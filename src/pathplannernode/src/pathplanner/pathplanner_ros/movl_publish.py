"""Publish an already checked two-object MoveL route once, on explicit request."""

import argparse
import json
from pathlib import Path
import time

from geometry_msgs.msg import Point, Pose as PoseMsg, PoseArray, Quaternion
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException

from pathplanner.movl_check import BASE_LINK, JOINT_NAMES, TOOL_LINK, Pose, vector
from .movl_check_cli import positive, read_joint_states


TOPIC = '/path_planner/cartesian_path'


def pose_message(pose):
    return PoseMsg(
        position=Point(x=float(pose.position[0]), y=float(pose.position[1]),
                       z=float(pose.position[2])),
        orientation=Quaternion(**dict(zip('xyzw', map(float, pose.rotation.as_quat())))),
    )


def load_checked_route(report):
    if report['frame_id'] != BASE_LINK or report['pose_link'] != TOOL_LINK:
        raise ValueError(f'路径必须是 {BASE_LINK} 下的 {TOOL_LINK} 位姿')
    if tuple(report['joint_names']) != JOINT_NAMES:
        raise ValueError('报告的关节顺序与 arm2 不匹配')
    pair = report['transition']
    if pair['from_object'] == pair['to_object']:
        raise ValueError('转场必须连接两个不同物体')
    [route] = report['objects']
    if route['object_id'] != f"{pair['from_object']}->{pair['to_object']}":
        raise ValueError('报告的物体顺序与转场不匹配')
    if route['status'] not in ('pass', 'warning'):
        raise ValueError(f"整条路线未通过检查: {route['status']}")
    segments = route['segments']
    if not any(row['phase'] == 'transition' for row in segments):
        raise ValueError('报告缺少转场段')

    message = PoseArray()
    message.header.frame_id = BASE_LINK
    previous = None
    warnings = []
    for index, row in enumerate(segments, 1):
        label = row['to_label']
        if row['to_point'] != index or row['from_point'] != (index - 1 or 'start'):
            raise ValueError(f'报告中第 {index} 段的顺序不连续')
        if row['status'] not in ('pass', 'warning') or row['samples_checked'] < 1:
            raise ValueError(f"目标 {label} 未通过检查: {row['status']}")
        start = Pose.from_json(row['start_pose'])
        if previous is not None and (
            np.linalg.norm(start.position - previous.position) > 1e-6
            or (start.rotation.inv() * previous.rotation).magnitude() > 1e-6
        ):
            raise ValueError(f'目标 {label} 与前一段不连续')
        previous = Pose.from_json(row['target_pose'])
        message.poses.append(pose_message(previous))
        if row['status'] == 'warning':
            warnings.append(label)
    start = vector(report['start_joints_rad'], len(JOINT_NAMES), '报告起始关节角')
    return message, start, warnings


def verify_start(planned, actual, tolerance_deg):
    delta = np.abs(np.rad2deg(np.asarray(actual) - planned))
    joint = int(np.argmax(delta))
    if delta[joint] > tolerance_deg:
        raise ValueError(f'{JOINT_NAMES[joint]} 与报告起始角相差 {delta[joint]:.2f}°，'
                         '请从当前姿态重新运行 movl_check')


def main():
    parser = argparse.ArgumentParser(description='向笛卡尔路径话题一次性发布已检查的双物体路线')
    parser.add_argument('report', type=Path, help='movl_check --transition 生成的 movl_transition.json')
    parser.add_argument('--send', action='store_true', help='实际发布到机械臂执行话题')
    parser.add_argument('--joint-states', default='/arm2_manual/joint_states',
                        help='发布前读取实际六轴反馈的话题')
    parser.add_argument('--timeout', type=positive, default=5.0, help='等待订阅者或反馈的秒数')
    parser.add_argument('--start-tolerance-deg', type=positive, default=1.0,
                        help='允许当前姿态和报告起始姿态的最大单轴差，单位度')
    args = parser.parse_args()

    node = None
    try:
        report = json.loads(args.report.read_text(encoding='utf-8'))
        message, planned_start, warnings = load_checked_route(report)
        print(f"路线 {report['objects'][0]['object_id']}，共 {len(message.poses)} 个目标，"
              f"坐标系 {BASE_LINK}")
        if warnings:
            print(f'有运动学警告的目标: {", ".join(warnings)}')
        if not args.send:
            print(f'仅验证报告。加 --send 才会发布到 {TOPIC}。')
            return 0

        rclpy.init(args=[])
        node = rclpy.create_node('movl_publish')
        publisher = node.create_publisher(PoseArray, TOPIC, 1)
        deadline = time.monotonic() + args.timeout
        while rclpy.ok() and publisher.get_subscription_count() == 0:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise ValueError(f'{TOPIC} 没有匹配订阅者')
            rclpy.spin_once(node, timeout_sec=min(.1, remaining))
        actual = read_joint_states(node, args.joint_states, args.timeout)
        verify_start(planned_start, actual, args.start_tolerance_deg)
        if publisher.get_subscription_count() == 0:
            raise ValueError(f'{TOPIC} 的订阅者已断开')
        message.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(message)
        if not publisher.wait_for_all_acked(Duration(seconds=args.timeout)):
            print('已发布，但未确认 DDS 收包。请先核对硬件日志，避免重复发送。')
            return 2
        print(f'已向 {TOPIC} 发布一次，DDS 已确认收包。执行进度请查看硬件节点日志。')
        return 0
    except (KeyError, TypeError, ValueError, OSError) as exc:
        print(f'路径发布未完成: {exc}')
        return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    finally:
        if node is not None:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
