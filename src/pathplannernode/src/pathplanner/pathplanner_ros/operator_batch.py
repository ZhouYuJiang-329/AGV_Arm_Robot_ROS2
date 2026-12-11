"""ROS bridge for the operator UI, reusing the existing RGB-D batch planner."""
import base64
from collections import deque
from dataclasses import asdict
import json
import math
import re
from types import SimpleNamespace
import threading
import time

import cv2
import numpy as np
import rclpy
from arm_manual_interfaces.msg import CheckedPath
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Header, Int32, String

from pathplanner.movl_check import BASE_LINK
from pathplanner.sam_segmentation import SelectedObject, object_color, validate_prompts
from .batch_execution import check_batch_route, find_scan_bypass, load_model, repairable_scan_segment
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
        self.mask_cache = {}
        self.frame_settings = None
        self.plan_settings = None
        self.repairable_failure = None
        self.scan_gap = None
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
            if operation == 'preview':
                revision = request['revision']
                if type(revision) is not int or revision < 1:
                    raise ValueError('无效的掩码预览版本')
                try:
                    if self.processing or self.route_stamp is not None:
                        raise ValueError('规划或机械臂执行仍在进行')
                    if owner != self.owner or self.frame is None:
                        raise ValueError('冻结帧已失效，请重新冻结 RGB-D')
                    self.start_mask_preview(owner, revision, request['objects'],
                                            self.request_settings(request))
                except (ValueError, KeyError, TypeError, RuntimeError) as error:
                    self.publish(owner, 'mask_preview', str(error), revision=revision)
                return
            if self.processing or self.route_stamp is not None:
                self.publish(owner, 'blocked', '规划或机械臂执行仍在进行')
                return
            if operation == 'freeze':
                self.freeze(owner)
            elif owner != self.owner or self.frame is None:
                raise ValueError('冻结帧已失效，请重新冻结 RGB-D')
            elif operation == 'plan':
                self.start_plan(owner, request.get('objects', request.get('points')),
                                self.request_settings(request))
            elif operation == 'execute':
                self.execute(owner)
            elif operation == 'invalidate':
                self.prepared = None
                self.repairable_failure = None
            elif operation == 'recheck':
                self.start_recheck(owner)
            elif operation == 'repair':
                self.start_repair(owner)
            elif operation == 'reset':
                self.clear_markers(self.frame[2])
                self.owner = self.frame = self.transform = self.prepared = self.record = None
                self.mask_cache.clear()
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
            settings = self.node.scan_settings()
            record = ScanArchive(directory, frame, transform)
            self.owner, self.frame, self.transform = owner, frame, transform
            self.record = record
            self.prepared = None
            self.last_results = []
            self.mask_cache.clear()
            self.frame_settings = settings
            self.plan_settings = None
            self.repairable_failure = self.scan_gap = None
            self.completed.clear()
            self.can_resume = False
            self.clear_markers(stamp)
            self.publish(owner, 'frozen', '已冻结 RGB-D，按执行顺序点击各物体',
                         image=self.preview(color), record_dir=str(record.directory), completed=[],
                         scan_settings_defaults=asdict(settings))
        except (ValueError, RuntimeError, OSError, cv2.error) as error:
            self.publish(owner, 'error', str(error))
        finally:
            self.processing = False

    def clear_markers(self, stamp):
        self.node.batch_preview_pub.publish(
            build_batch_markers(Header(stamp=stamp, frame_id='camera_color_frame'), []))
        if self.node.batch_execute:
            self.node.execution_preview_pub.publish(report_markers([]))

    def validate_objects(self, prompts):
        if not isinstance(prompts, list) or not 1 <= len(prompts) <= MAX_OBJECTS:
            raise ValueError(f'请选择 1 至 {MAX_OBJECTS} 个物体')
        objects = []
        seeds = set()
        for number, prompt in enumerate(prompts, 1):
            if isinstance(prompt, dict):
                points, labels, _ = validate_prompts(self.frame[0].shape, prompt['points'], prompt['labels'])
            else:
                points, labels, _ = validate_prompts(self.frame[0].shape, [prompt], [1])
            if len(set(map(tuple, points))) != len(points):
                raise ValueError(f'物体 #{number} 的提示点有重复')
            seed = tuple(next(point for point, label in zip(points, labels) if label == 1))
            if seed in seeds:
                raise ValueError('不同物体不能使用同一个起始正点')
            seeds.add(seed)
            objects.append((points, labels))
        return objects

    def request_settings(self, request):
        if 'settings' not in request:
            return self.frame_settings
        try:
            return self.frame_settings.override(request['settings'])
        except TypeError as error:
            raise ValueError(f'无效的规划设置：{error}') from error

    def start_mask_preview(self, owner, revision, prompts, settings):
        objects = self.validate_objects(prompts)
        self.prepared = self.repairable_failure = None
        self.processing = True
        try:
            threading.Thread(target=self.mask_preview, args=(owner, revision, objects, settings),
                             daemon=True).start()
        except RuntimeError:
            self.processing = False
            raise

    def mask_preview(self, owner, revision, objects, settings):
        fields = {}
        try:
            _, annotated, selected = self.segment_objects(objects, settings)
            fields['image'] = self.preview(annotated)
            fields['objects'] = [dict(id=obj.object_id, error=error) for obj, error in selected]
            valid = sum(error is None for _, error in selected)
            message = f'掩码预览 {valid}/{len(objects)} · 可调整正负点，或生成轨迹'
        except Exception as error:
            message = f'掩码预览失败：{error}'
        finally:
            self.processing = False
        self.publish(owner, 'mask_preview', message, revision=revision, **fields)

    def segment_objects(self, objects, settings):
        node = self.node
        color, depth, _ = self.frame
        node.configure_planner(settings)
        planner = node.planner
        planner.original_image = color
        planner.set_depth(depth)
        mask_key = settings.mask_key()
        annotated = color.copy()
        accepted_masks, selected, cache = [], [], {}
        for index, (points, labels) in enumerate(objects, 1):
            if not rclpy.ok(context=node.context):
                raise RuntimeError('规划节点正在关闭')
            try:
                key = (mask_key, tuple(map(tuple, points)), tuple(labels))
                if key in self.mask_cache:
                    mask, quality = self.mask_cache[key]
                else:
                    mask = planner.perform_segmentation(points, labels)
                    quality = planner.mask_quality_report
                cache[key] = mask, quality
                pixels = mask > .5
                count = np.count_nonzero(pixels)
                if not count:
                    raise ValueError('分割掩码为空')
                if any(np.count_nonzero(pixels & other) / min(count, other_count) > .8
                       for other, other_count in accepted_masks):
                    raise ValueError('与前面选择的物体掩码重叠，请检查选点')
                accepted_masks.append((pixels, count))
                color_bgr = np.asarray(object_color(index))
                annotated[pixels] = annotated[pixels] * .65 + color_bgr * .35
                selected.append((SelectedObject(index, points, labels, None, mask, quality), None))
            except Exception as error:
                selected.append((SimpleNamespace(object_id=index), str(error)))
        self.mask_cache = cache
        return planner, annotated, selected

    def start_plan(self, owner, prompts, settings):
        objects = self.validate_objects(prompts)
        self.prepared = None
        self.plan_settings = settings
        self.repairable_failure = self.scan_gap = None
        self.completed.clear()
        self.can_resume = False
        if self.node.batch_execute:
            self.node.execution_preview_pub.publish(report_markers([]))
        self.processing = True
        self.publish(owner, 'planning', '正在分割并规划各物体轨迹…')
        try:
            threading.Thread(target=self.plan, args=(owner, objects), daemon=True).start()
        except RuntimeError:
            self.processing = False
            raise

    def plan(self, owner, objects):
        try:
            node = self.node
            _, _, stamp = self.frame
            planner, annotated, selected_objects = self.segment_objects(objects, self.plan_settings)
            header = Header(stamp=stamp, frame_id=BASE_LINK if self.transform else 'camera_color_frame')
            results, summary = [], []
            for selected, error in selected_objects:
                if not rclpy.ok(context=node.context):
                    return
                poses = []
                if error is None:
                    try:
                        planner.plan_selected_mask(selected.mask, save_artifacts=False)
                        path = planner.local_frames_to_scan_points()
                        if not path or not np.isfinite(path).all():
                            raise ValueError('未生成有效位姿')
                        poses = [node.batch_pose(pose, self.transform) for pose in path]
                        if planner.scan_points:
                            cv2.polylines(annotated, [np.asarray(planner.scan_points, dtype=np.int32)],
                                          False, object_color(selected.object_id), 1, cv2.LINE_AA)
                    except Exception as exc:
                        error = str(exc)
                results.append((selected, poses, error))
                summary.append(dict(id=selected.object_id, count=len(poses), error=error))
            if not rclpy.ok(context=node.context):
                return
            self.record.plan(objects, results, annotated, header.frame_id,
                             settings=asdict(self.plan_settings))
            self.last_results = results
            check_execution = node.batch_execute and (
                not node.operator_shared_arm or self.execution_driver_ready())
            if check_execution or len(results) < 2:
                markers = build_batch_markers(header, results)
                route_detail = '预览模式'
            else:
                markers, route_detail = self.plan_transfer_preview(header, results)
            node.batch_preview_pub.publish(markers)
            if node.operator_shared_arm and not check_execution:
                route_detail += ' · 连接支持扫描的机械臂后可重新规划并执行'
            if check_execution:
                try:
                    if self.transform is None:
                        raise ValueError('冻结帧缺少机械臂基座 TF')
                    if any(error for _, _, error in results):
                        raise ValueError('存在未通过分割或轨迹规划的物体')
                    route_detail = self.check_route(results, allow_repair=True)
                except Exception as error:
                    route_detail = '执行检查未通过：' + str(error)
            self.publish(owner, 'planned', route_detail, image=self.preview(annotated),
                         objects=summary, executable=self.prepared is not None, resumable=False,
                         repairable=self.repairable_failure is not None, skipped_regions=[])
        except Exception as error:
            self.publish(owner, 'error', str(error))
        finally:
            self.processing = False

    def plan_transfer_preview(self, header, results):
        if any(error or not poses for _, poses, error in results):
            detail = '存在规划失败的物体，无法生成整批转场预览'
        elif header.frame_id != BASE_LINK:
            detail = '冻结帧缺少机械臂基座 TF，当前仅显示各物体扫描线'
        else:
            try:
                if self.model is None:
                    self.model = load_model()
                return (build_batch_markers(header, results, model=self.model,
                                            settings=self.plan_settings),
                        'RViz 紫色线为转场预览，尚未经过执行检查')
            except Exception as error:
                detail = f'转场预览生成失败：{error}'
        return build_batch_markers(header, results), detail

    def check_route(self, results, obstacle_top=None, *, allow_repair=False):
        initial = self.node.current_arm_joints()
        if self.model is None:
            self.model = load_model()
        report, message = check_batch_route(self.model, results, initial, allow_single=True,
                                            obstacle_top_m=obstacle_top, scan_gap=self.scan_gap,
                                            settings=self.plan_settings)
        self.record.checked_route(report, message)
        self.node.execution_preview_pub.publish(report_markers(
            report['objects'], skipped_regions=report.get('skipped_regions', [])))
        route_status = report['objects'][0]['status']
        if route_status not in ('pass', 'warning'):
            failed = next(segment for segment in report['objects'][0]['segments']
                          if segment['status'] == 'failed')
            if allow_repair and repairable_scan_segment(failed, results):
                self.repairable_failure = failed
            codes = ', '.join(issue['code'] for issue in failed['issues'])
            raise ValueError(f"{failed['from_label']} → {failed['to_label']}: {codes}")
        self.boundaries = object_boundaries(report)
        self.prepared = initial, message
        return f'剩余物体 MoveL 检查 {route_status}，共 {len(message.poses)} 点'

    def start_repair(self, owner):
        if self.repairable_failure is None or not self.node.batch_execute or self.completed:
            raise ValueError('当前没有可重规划的扫描段')
        self.processing = True
        self.publish(owner, 'planning', '正在尝试绕过失败区域并重新检查整批…',
                     executable=False, repairable=False)
        try:
            threading.Thread(target=self.repair, args=(owner,), daemon=True).start()
        except RuntimeError:
            self.processing = False
            raise

    def repair(self, owner):
        try:
            initial = self.node.current_arm_joints()
            checked = find_scan_bypass(
                self.model, self.last_results, initial, self.repairable_failure,
                keep_running=lambda: rclpy.ok(context=self.node.context),
                settings=self.plan_settings,
            )
            if not rclpy.ok(context=self.node.context):
                return
            if checked is None:
                raise ValueError('未找到通过整批 MoveL 检查的绕行路线')
            report, message = checked
            boundaries = object_boundaries(report)
            self.record.checked_route(report, message)
            skipped = report['skipped_regions']
            self.node.execution_preview_pub.publish(report_markers(
                report['objects'], skipped_regions=skipped))
            # The original scan lines include the omitted region. Show the checked
            # route and the dedicated skip markers in RViz for this candidate.
            self.node.batch_preview_pub.publish(build_batch_markers(Header(frame_id=BASE_LINK), []))
            self.scan_gap = skipped[0]
            self.repairable_failure = None
            self.boundaries = boundaries
            self.prepared = initial, message
            status = report['objects'][0]['status']
            self.publish(owner, 'planned', f'绕行后的整批 MoveL 检查 {status}，请在 RViz 核对',
                         executable=True, repairable=False, skipped_regions=skipped)
        except Exception as error:
            self.publish(owner, 'planned', str(error), executable=False, repairable=True)
        finally:
            self.processing = False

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

    def execution_driver_ready(self):
        node = self.node
        return all([info.node_name for info in lookup(topic)] == ['agv_hardware_topic_node']
                   for topic, lookup in ((node.output_cartesian_path_topic,
                                          node.get_subscriptions_info_by_topic),
                                         (DRIVER_STATUS, node.get_publishers_info_by_topic)))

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
            detail = '机械臂上电状态未确认'
            if node.operator_shared_arm:
                detail += '，请到「机械臂」页使能后返回'
            raise ValueError(detail)
        if not self.execution_driver_ready():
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
            output = (CheckedPath(trajectory=message, start_joints_rad=initial.tolist())
                      if node.operator_shared_arm else message)
            node.cartesian_path_pub.publish(output)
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
