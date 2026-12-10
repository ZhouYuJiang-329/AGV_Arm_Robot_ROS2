"""ROS bridge for the operator UI, reusing the existing RGB-D batch planner."""
import base64
import json
from types import SimpleNamespace
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.time import Time
from std_msgs.msg import Header, Int32, String

from pathplanner.movl_check import BASE_LINK
from pathplanner.sam_segmentation import SelectedObject, object_color, validate_prompts
from .batch_execution import check_batch_route, load_model
from .batch_preview import build_batch_markers
from .movl_check_cli import report_markers
from .movl_publish import verify_start
from tf2_ros import TransformException

COMMAND = '/path_planner/operator/command'
STATUS = '/path_planner/operator/status'
DRIVER_STATUS = '/arm2_path/status'
MAX_OBJECTS = 20


class OperatorBatch:
    def __init__(self, node):
        self.node = node
        self.owner = None
        self.frame = None
        self.transform = None
        self.prepared = None
        self.model = None
        self.processing = False
        self.route_stamp = None
        self.power = None
        self.freeze_timer = None
        self.status = node.create_publisher(String, STATUS, 10)
        self.commands = node.create_subscription(String, COMMAND, self.command, 10)
        self.power_sub = node.create_subscription(Int32, '/arm2_manual/power_state', self.power_state, 1)
        self.driver_sub = node.create_subscription(String, DRIVER_STATUS, self.driver_status, 10)

    def publish(self, owner, state, message, **fields):
        if rclpy.ok(context=self.node.context):
            self.status.publish(String(data=json.dumps(dict(
                owner=owner, state=state, message=message, **fields), ensure_ascii=False)))

    def power_state(self, msg):
        self.power = (time.monotonic(), msg.data)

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
            elif operation == 'reset':
                self.clear_markers(self.frame[2])
                self.owner = self.frame = self.transform = self.prepared = None
            else:
                raise ValueError(f'未知批量规划操作：{operation}')
        except (KeyError, TypeError, ValueError, RuntimeError) as error:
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
            self.owner, self.frame, self.transform = owner, frame, transform
            self.prepared = None
            self.clear_markers(stamp)
            self.publish(owner, 'frozen', '已冻结 RGB-D，按执行顺序点击各物体',
                         image=self.preview(color))
        except (ValueError, RuntimeError, cv2.error) as error:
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
            node.batch_preview_pub.publish(build_batch_markers(header, results))
            route_detail = '预览模式'
            if node.batch_execute:
                try:
                    if self.transform is None:
                        raise ValueError('冻结帧缺少机械臂基座 TF')
                    if any(error for _, _, error in results):
                        raise ValueError('存在未通过分割或轨迹规划的物体')
                    initial = node.current_arm_joints()
                    if self.model is None:
                        self.model = load_model()
                    report, message = check_batch_route(self.model, results, initial)
                    node.execution_preview_pub.publish(report_markers(report['objects']))
                    route_status = report['objects'][0]['status']
                    if route_status not in ('pass', 'warning'):
                        failed = next(segment for segment in report['objects'][0]['segments']
                                      if segment['status'] == 'failed')
                        codes = ', '.join(issue['code'] for issue in failed['issues'])
                        raise ValueError(f"{failed['from_label']} → {failed['to_label']}: {codes}")
                    self.prepared = initial, message
                    route_detail = f'整批 MoveL 检查 {route_status}，共 {len(message.poses)} 点'
                except Exception as error:
                    route_detail = '执行检查未通过：' + str(error)
            self.publish(owner, 'planned', route_detail, image=self.preview(annotated),
                         objects=summary, executable=self.prepared is not None)
        except Exception as error:
            self.publish(owner, 'error', str(error))
        finally:
            self.processing = False

    def execute(self, owner):
        node = self.node
        if not node.batch_execute or self.prepared is None:
            raise ValueError('当前没有通过整批执行检查的路径')
        if {'navigation_guard', 'controller_server', 'operator_manual_agv_gate'}.intersection(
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
        initial, message = self.prepared
        verify_start(initial, node.current_arm_joints(), tolerance_deg=1.0)
        stamp = node.get_clock().now().to_msg()
        message.header.stamp = stamp
        self.route_stamp = f'{stamp.sec}:{stamp.nanosec}'
        try:
            node.cartesian_path_pub.publish(message)
        except Exception:
            self.route_stamp = None
            raise
        self.prepared = None
        self.publish(owner, 'submitted', '路径已提交，等待驱动确认…')

    def driver_status(self, msg):
        stamp, _, data = msg.data.partition('|')
        if stamp != self.route_stamp:
            return
        state, _, message = data.partition('|')
        if state in {'completed', 'failed'}:
            self.route_stamp = None
        if state in {'executing', 'completed', 'failed'}:
            self.publish(self.owner, state, message)
