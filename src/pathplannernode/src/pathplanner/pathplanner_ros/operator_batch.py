"""ROS bridge for the operator UI, reusing the existing RGB-D batch planner."""
import base64
from collections import deque
import json
import math
import re
from types import SimpleNamespace
import threading
import time

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Header, Int32, String

from pathplanner.movl_check import BASE_LINK
from pathplanner.sam_segmentation import SelectedObject, object_color, validate_prompts
from .batch_execution import check_batch_route, load_model
from .batch_preview import build_batch_markers
from .movl_check_cli import report_markers
from .movl_publish import verify_start
from .scan_archive import ScanArchive
from tf2_ros import TransformException

COMMAND = '/path_planner/operator/command'
STATUS = '/path_planner/operator/status'
DRIVER_STATUS = '/arm2_path/status'
MAX_OBJECTS = 20


def object_boundaries(report):
    segments = report['objects'][0]['segments']
    boundaries = {}
    for point, segment in enumerate(segments, 1):
        match = re.search(r'#(\d+):\d+$', segment['to_label'])
        if match:
            boundaries[int(match[1])] = point
    if set(boundaries) != set(report['object_order']):
        raise ValueError('整批轨迹缺少物体进度边界')
    return boundaries


class OperatorBatch:
    def __init__(self, node):
        self.node = node
        self.owner = None
        self.frame = None
        self.transform = None
        self.prepared = None
        self.record = None
        self.last_results = []
        self.completed = set()
        self.boundaries = {}
        self.done_points = 0
        self.can_resume = False
        self.joint_samples = deque()
        self.odom_since = self.odom_at = self.odom_stamp = 0
        self.model = None
        self.processing = False
        self.route_stamp = None
        self.power = None
        self.freeze_timer = None
        self.status = node.create_publisher(String, STATUS, 10)
        self.commands = node.create_subscription(String, COMMAND, self.command, 10)
        self.power_sub = node.create_subscription(Int32, '/arm2_manual/power_state', self.power_state, 1)
        self.driver_sub = node.create_subscription(String, DRIVER_STATUS, self.driver_status, 10)
        self.odom_sub = node.create_subscription(Odometry, '/odom', self.odometry, qos_profile_sensor_data)

    def publish(self, owner, state, message, **fields):
        if rclpy.ok(context=self.node.context):
            self.status.publish(String(data=json.dumps(dict(
                owner=owner, state=state, message=message, **fields), ensure_ascii=False)))

    def power_state(self, msg):
        self.power = (time.monotonic(), msg.data)

    def odometry(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp <= self.odom_stamp:
            return
        now = time.monotonic()
        age = (self.node.get_clock().now().nanoseconds - stamp) / 1e9
        twist = msg.twist.twist
        valid = (msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link'
                 and 0 <= age <= .5 and math.hypot(twist.linear.x, twist.linear.y) < .01
                 and abs(twist.angular.z) < .02)
        if not valid:
            self.odom_since = 0
        elif not self.odom_since or now - self.odom_at > .3:
            self.odom_since = now
        self.odom_at, self.odom_stamp = now, stamp

    def observe_joints(self, positions):
        now = time.monotonic()
        if self.joint_samples and now - self.joint_samples[-1][0] > .25:
            self.joint_samples.clear()
        self.joint_samples.append((now, positions))
        while len(self.joint_samples) > 1 and self.joint_samples[1][0] <= now - .5:
            self.joint_samples.popleft()

    def stopped_joints(self):
        return (len(self.joint_samples) >= 2 and time.monotonic() - self.joint_samples[-1][0] < .25
                and self.joint_samples[-1][0] - self.joint_samples[0][0] >= .5
                and np.max(np.ptp([positions for _, positions in self.joint_samples], axis=0))
                < math.radians(.05))

    @staticmethod
    def preview(image):
        success, data = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not success:
            raise ValueError('无法编码 RGB 预览')
        return base64.b64encode(data).decode('ascii')

    def command(self, msg):
        owner = None
        try:
            request = json.loads(msg.data)
            owner, operation = request['owner'], request['op']
            if not isinstance(owner, str) or not owner or len(owner) > 64:
                return
            if self.processing or self.route_stamp is not None:
                self.publish(owner, 'blocked', '规划或机械臂执行仍在进行')
                return
            if operation == 'freeze':
                self.freeze(owner)
            elif owner != self.owner or self.frame is None:
                raise ValueError('冻结帧已失效，请重新冻结 RGB-D')
            elif operation == 'plan':
                self.start_plan(owner, request['points'])
            elif operation == 'execute':
                self.execute(owner)
            elif operation == 'recheck':
                self.start_recheck(owner)
            elif operation == 'reset':
                self.clear_markers(self.frame[2])
                self.owner = self.frame = self.transform = self.prepared = self.record = None
            else:
                raise ValueError(f'未知批量规划操作：{operation}')
        except (KeyError, TypeError, ValueError, RuntimeError, OSError) as error:
            if isinstance(owner, str):
                self.publish(owner, 'error', str(error))

    def freeze(self, owner):
        frame = self.node.latest_batch_frame()
        if frame is None:
            raise ValueError('等待时间同步的 RGB 和深度图')
        color, depth, stamp = frame
        age = (self.node.get_clock().now().nanoseconds - Time.from_msg(stamp).nanoseconds) / 1e9
        if not 0 <= age < 1.0 or not (stamp.sec or stamp.nanosec):
            raise ValueError('RGB-D 帧已过期')
        if depth.shape != color.shape[:2]:
            raise ValueError('RGB 和配准深度图的分辨率不一致')
        self.processing = True
        deadline = time.monotonic() + .25
        self.freeze_timer = self.node.create_timer(.03, lambda: self.finish_freeze(owner, frame, deadline))

    def finish_freeze(self, owner, frame, deadline):
        color, _, stamp = frame
        transform = None
        try:
            transform = self.node.tf_buffer.lookup_transform(
                BASE_LINK, 'camera_color_frame', Time.from_msg(stamp))
        except TransformException:
            if time.monotonic() < deadline:
                return
        self.node.destroy_timer(self.freeze_timer)
        self.freeze_timer = None
        try:
            directory = self.node.get_parameter('operator_record_directory').value
            record = ScanArchive(directory, frame, transform)
            self.owner, self.frame, self.transform = owner, frame, transform
            self.record = record
            self.prepared = None
            self.last_results = []
            self.completed.clear()
            self.can_resume = False
            self.clear_markers(stamp)
            self.publish(owner, 'frozen', '已冻结 RGB-D，按执行顺序点击各物体',
                         image=self.preview(color), record_dir=str(record.directory), completed=[])
        except (ValueError, RuntimeError, OSError, cv2.error) as error:
            self.publish(owner, 'error', str(error))
        finally:
            self.processing = False

    def clear_markers(self, stamp):
        self.node.batch_preview_pub.publish(
            build_batch_markers(Header(stamp=stamp, frame_id='camera_color_frame'), []))
        if self.node.batch_execute:
            self.node.execution_preview_pub.publish(report_markers([]))

    def start_plan(self, owner, prompts):
        if not isinstance(prompts, list) or not 1 <= len(prompts) <= MAX_OBJECTS:
            raise ValueError(f'请选择 1 至 {MAX_OBJECTS} 个物体')
        points, _, _ = validate_prompts(self.frame[0].shape, prompts, [1] * len(prompts), None)
        if len(set(map(tuple, points))) != len(points):
            raise ValueError('同一个像素只能选一次')
        self.prepared = None
        self.completed.clear()
        self.can_resume = False
        if self.node.batch_execute:
            self.node.execution_preview_pub.publish(report_markers([]))
        self.processing = True
        self.publish(owner, 'planning', '正在分割并规划各物体轨迹…')
        try:
            threading.Thread(target=self.plan, args=(owner, points), daemon=True).start()
        except RuntimeError:
            self.processing = False
            raise

    def plan(self, owner, points):
        try:
            node = self.node
            color, depth, stamp = self.frame
            node.configure_planner()
            planner = node.planner
            planner.original_image = color
            planner.set_depth(depth)
            header = Header(stamp=stamp, frame_id=BASE_LINK if self.transform else 'camera_color_frame')
            annotated = color.copy()
            results, summary, masks = [], [], []
            for index, point in enumerate(points, 1):
                if not rclpy.ok(context=node.context):
                    return
                poses, error = [], None
                selected = SimpleNamespace(object_id=index)
                color_bgr = object_color(index)
                try:
                    mask = planner.perform_segmentation([point], [1])
                    pixels = mask > .5
                    count = np.count_nonzero(pixels)
                    if not count:
                        raise ValueError('分割掩码为空')
                    if any(np.count_nonzero(pixels & other) / min(count, other_count) > .8
                           for other, other_count in masks):
                        raise ValueError('与前面选择的物体掩码重叠，请检查选点')
                    masks.append((pixels, count))
                    selected = SelectedObject(index, [list(map(int, point))], [1], None, mask,
                                              planner.mask_quality_report)
                    annotated[pixels] = (annotated[pixels] * .65 + np.asarray(color_bgr) * .35)
                    planner.plan_selected_mask(mask, save_artifacts=False)
                    path = planner.local_frames_to_scan_points()
                    if not path or not np.isfinite(path).all():
                        raise ValueError('未生成有效位姿')
                    poses = [node.batch_pose(pose, self.transform) for pose in path]
                    if planner.scan_points:
                        cv2.polylines(annotated, [np.asarray(planner.scan_points, dtype=np.int32)],
                                      False, color_bgr, 1, cv2.LINE_AA)
                except Exception as exc:
                    error = str(exc)
                results.append((selected, poses, error))
                summary.append(dict(id=index, count=len(poses), error=error))
            if not rclpy.ok(context=node.context):
                return
            self.record.plan(points, results, annotated, header.frame_id)
            self.last_results = results
            node.batch_preview_pub.publish(build_batch_markers(header, results))
            route_detail = '预览模式'
            if node.batch_execute:
                try:
                    if self.transform is None:
                        raise ValueError('冻结帧缺少机械臂基座 TF')
                    if any(error for _, _, error in results):
                        raise ValueError('存在未通过分割或轨迹规划的物体')
                    route_detail = self.check_route(results)
                except Exception as error:
                    route_detail = '执行检查未通过：' + str(error)
            self.publish(owner, 'planned', route_detail, image=self.preview(annotated),
                         objects=summary, executable=self.prepared is not None, resumable=False)
        except Exception as error:
            self.publish(owner, 'error', str(error))
        finally:
            self.processing = False

    def check_route(self, results, obstacle_top=None):
        initial = self.node.current_arm_joints()
        if self.model is None:
            self.model = load_model()
        report, message = check_batch_route(self.model, results, initial, allow_single=True,
                                            obstacle_top_m=obstacle_top)
        self.record.checked_route(report, message)
        self.node.execution_preview_pub.publish(report_markers(report['objects']))
        route_status = report['objects'][0]['status']
        if route_status not in ('pass', 'warning'):
            failed = next(segment for segment in report['objects'][0]['segments']
                          if segment['status'] == 'failed')
            codes = ', '.join(issue['code'] for issue in failed['issues'])
            raise ValueError(f"{failed['from_label']} → {failed['to_label']}: {codes}")
        self.boundaries = object_boundaries(report)
        self.prepared = initial, message
        return f'剩余物体 MoveL 检查 {route_status}，共 {len(message.poses)} 点'

    def start_recheck(self, owner):
        if not self.can_resume or not self.stopped_joints():
            raise ValueError('等待机械臂实际停稳，再检查未完成物体')
        remaining = [row for row in self.last_results if row[0].object_id not in self.completed]
        if not remaining:
            raise ValueError('没有未完成的物体')
        scene_top = max(pose.position.z for _, poses, _ in self.last_results for pose in poses)
        self.prepared = None
        self.processing = True
        self.publish(owner, 'planning', '正在从当前关节姿态检查剩余轨迹…', executable=False)
        try:
            threading.Thread(target=self.recheck, args=(owner, remaining, scene_top), daemon=True).start()
        except RuntimeError:
            self.processing = False
            raise

    def recheck(self, owner, remaining, scene_top):
        try:
            detail = self.check_route(remaining, scene_top)
            self.publish(owner, 'planned', detail, executable=True, resumable=False,
                         completed=sorted(self.completed))
        except Exception as error:
            self.publish(owner, 'failed', '剩余轨迹检查失败：' + str(error), executable=False,
                         resumable=True, completed=sorted(self.completed))
        finally:
            self.processing = False

    def execute(self, owner):
        node = self.node
        if not node.batch_execute or self.prepared is None:
            raise ValueError('当前没有通过整批执行检查的路径')
        if {'navigation_guard', 'controller_server', 'operator_manual_agv_gate',
            'robot_move', 'robot_move_node', 'universal_robot_driver'}.intersection(
                node.get_node_names()):
            raise ValueError('请先结束 AGV 导航或手动控制链路')
        if node.count_publishers('/arm2_manual/heartbeat'):
            raise ValueError('请先结束机械臂手动控制和实时标定会话')
        if not self.power or time.monotonic() - self.power[0] > .5 or self.power[1] != 0:
            raise ValueError('机械臂上电状态未确认')
        if not all([info.node_name for info in lookup(topic)] == ['agv_hardware_topic_node']
                   for topic, lookup in ((node.output_cartesian_path_topic,
                                          node.get_subscriptions_info_by_topic),
                                         (DRIVER_STATUS, node.get_publishers_info_by_topic))):
            raise ValueError('需要单一的带执行反馈的 arm2 驱动')
        if node.count_publishers(node.output_cartesian_path_topic) != 1:
            raise ValueError('存在其他机械臂路径发布者')
        now = time.monotonic()
        if node.get_parameter('operator_require_stationary').value and (
                not self.odom_since or now - self.odom_at > .3 or now - self.odom_since < .5):
            raise ValueError('需要连续有效的底盘停稳反馈')
        initial, message = self.prepared
        verify_start(initial, node.current_arm_joints(), tolerance_deg=1.0)
        stamp = node.get_clock().now().to_msg()
        message.header.stamp = stamp
        route_id = f'{stamp.sec}:{stamp.nanosec}'
        if self.record is not None:
            self.record.attempt(route_id, list(self.boundaries))
        self.route_stamp = route_id
        self.done_points = 0
        self.can_resume = False
        try:
            node.cartesian_path_pub.publish(message)
        except Exception:
            self.route_stamp = None
            if self.record is not None:
                self.record.progress('failed', '路径未能发布', sorted(self.completed), 0)
            raise
        self.prepared = None
        self.publish(owner, 'submitted', '路径已提交，等待驱动确认…', resumable=False)

    def driver_status(self, msg):
        stamp, _, data = msg.data.partition('|')
        if stamp != self.route_stamp:
            return
        state, _, data = data.partition('|')
        count, separator, detail = data.partition('|')
        message = detail if separator and count.isdecimal() else data
        if separator and count.isdecimal():
            self.done_points = max(self.done_points, int(count))
        elif state == 'completed' and self.boundaries:
            self.done_points = max(self.boundaries.values())
        previous = set(self.completed)
        self.completed.update(obj for obj, point in self.boundaries.items() if point <= self.done_points)
        current = next((obj for obj in self.boundaries if obj not in self.completed), None)
        if state in {'completed', 'failed'}:
            self.route_stamp = None
        if state == 'failed':
            self.can_resume = current is not None and bool(self.last_results)
        if state not in {'executing', 'progress', 'completed', 'failed'}:
            return
        if state == 'progress' and self.completed == previous:
            return
        if state in {'executing', 'progress'} and current is not None:
            message = f'执行至物体 #{current}，已完成 {len(self.completed)}/{len(self.last_results)} 个物体'
        if state == 'failed' and current is not None:
            message = f'物体 #{current} 未完成 · {message}'
        output_state = 'executing' if state == 'progress' else state
        if self.record is not None:
            try:
                self.record.progress(output_state, message, sorted(self.completed), self.done_points)
            except OSError as error:
                message += f' · 记录写入失败：{error}'
        self.publish(self.owner, output_state, message, completed=sorted(self.completed),
                     current_object=current, resumable=self.can_resume)
