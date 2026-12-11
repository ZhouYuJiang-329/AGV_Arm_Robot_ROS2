#!/usr/bin/env python3
"""
ROS2 路径规划节点 - 完整版
支持交互模式（cv2弹窗）和话题触发模式
发布 3D 路径点 (PointCloud2)
"""
import json
from dataclasses import fields
from pathlib import Path

import rclpy
from arm_manual_interfaces.msg import CheckedPath
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, Image, CameraInfo, JointState
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import Header, String
from geometry_msgs.msg import PointStamped, PoseArray, Pose, Point,TransformStamped, PoseStamped
from tf2_geometry_msgs import do_transform_pose_stamped
from cv_bridge import CvBridge
import numpy as np
import threading
import time

# 导入路径规划模块
from pathplanner.attention_path_ros2 import InteractiveSegmentationROS2
from pathplanner.sam_segmentation import SamSegmenter, select_interactive_mask, validate_prompts
from pathplanner.scan_settings import ScanSettings
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray

from .batch_preview import build_batch_markers, save_batch_preview
from .batch_execution import (
    FEEDBACK_TOPIC, PREVIEW_TOPIC, SHARED_PATH_TOPIC, check_batch_route, confirm_route,
    joint_positions, load_model,
)
from .movl_check_cli import report_markers, write_report
from .movl_publish import verify_start
from .operator_batch import OperatorBatch
from pathplanner.movl_check import BASE_LINK

class PathPlannerROS2Node(Node):
    """
    ROS2 路径规划节点
    
    功能:
    - 订阅彩色图像 (/camera/color)
    - 订阅深度图像 (/camera/depth)
    - 订阅点击点 (/click_point) - 像素坐标
    - 发布 3D 路径点 (/path_planner/3d_path)
    - 支持交互模式: 弹窗选择点击点
    """
    
    def __init__(self):
        super().__init__('pathplanner_ros2_node')
        
        # 声明参数
        self.declare_parameters(
            namespace='',
            parameters=[
                ('color_topic', 'color/image_raw'),
                ('depth_topic', 'depth/image_raw'),
                ('click_point_topic', '/click_point'),
                ('prompt_topic', '/path_planner/prompts'),
                ('output_3d_path_topic', '/path_planner/path_3d'),
                ('output_cartesian_path_topic', '/path_planner/cartesian_path'),
                ('scan_mode', 'Long'),
                ('spacing', 10),
                ('interpolation_points', ScanSettings.interpolation_points),
                ('alternate_interpolation_points', ScanSettings.alternate_interpolation_points),
                ('transfer_lift_mm', ScanSettings.transfer_lift_mm),
                ('transfer_clearance_mm', ScanSettings.transfer_clearance_mm),
                ('shrink_factor', -1),
                ('mask_safety_margin_mm', 10.0),
                ('mask_min_area_ratio', 0.0005),
                ('mask_max_area_ratio', 0.95),
                ('mask_min_depth_valid_ratio', 0.5),
                ('fx', 578.62),
                ('fy', 578.62),
                ('cx', 321.15),
                ('cy', 242.26),
                ('model_path', ''),
                ('sam_device', 'auto'),
                ('sam_confidence', 0.25),
                ('enable_visualization', False),
                ('interactive_mode', False),
                ('batch_mode', False),
                ('batch_execute', False),
                ('operator_mode', False),
                ('operator_shared_arm', False),
                ('operator_record_directory', str(Path.home() / 'agv_scan_tasks')),
                ('operator_require_stationary', False),
                ('batch_max_rgbd_skew_ms', 100.0),  # 是否启用交互模式
            ]
        )
        
        # 获取参数
        self.color_topic = self.get_parameter('color_topic').value
        self.depth_topic = self.get_parameter('depth_topic').value
        self.click_point_topic = self.get_parameter('click_point_topic').value
        self.prompt_topic = self.get_parameter('prompt_topic').value
        self.output_3d_path_topic = self.get_parameter('output_3d_path_topic').value
        self.output_cartesian_path_topic = self.get_parameter('output_cartesian_path_topic').value
        self.enable_visualization = self.get_parameter('enable_visualization').value
        self.operator_mode = self.get_parameter('operator_mode').value
        self.operator_shared_arm = (
            self.operator_mode and self.get_parameter('operator_shared_arm').value)
        self.batch_mode = self.operator_mode or self.get_parameter('batch_mode').value
        self.batch_execute = self.batch_mode and (
            self.operator_shared_arm or self.get_parameter('batch_execute').value)
        if self.operator_shared_arm:
            self.output_cartesian_path_topic = SHARED_PATH_TOPIC
        self.interactive_mode = not self.operator_mode and (
            self.batch_mode or self.get_parameter('interactive_mode').value)
        self.batch_max_rgbd_skew_ms = self.get_parameter('batch_max_rgbd_skew_ms').value
        self.arm_feedback = None
        self.execution_model = None
        # QoS 配置
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # 订阅话题
        self.color_sub = self.create_subscription(
            Image, self.color_topic, self.color_callback, qos
        )
        self.depth_sub = self.create_subscription(
            Image, self.depth_topic, self.depth_callback, qos
        )
        if self.batch_mode:
            preview_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.batch_preview_pub = self.create_publisher(
                MarkerArray, '/path_planner/batch_preview', preview_qos
            )
            if self.batch_execute:
                path_type = CheckedPath if self.operator_shared_arm else PoseArray
                self.cartesian_path_pub = self.create_publisher(path_type, self.output_cartesian_path_topic, 1)
                self.execution_preview_pub = self.create_publisher(MarkerArray, PREVIEW_TOPIC, preview_qos)
                self.arm_feedback_sub = self.create_subscription(
                    JointState, FEEDBACK_TOPIC, self.arm_feedback_callback, qos_profile_sensor_data)
        else:
            self.click_sub = self.create_subscription(
                PointStamped, self.click_point_topic, self.click_callback, qos
            )
            self.prompt_sub = self.create_subscription(
                String, self.prompt_topic, self.prompt_callback, qos
            )
            self.path_3d_pub = self.create_publisher(PointCloud2, self.output_3d_path_topic, 10)
            self.cartesian_path_pub = self.create_publisher(PoseArray, self.output_cartesian_path_topic, 10)

        # 工具
        self.bridge = CvBridge()
        
        # 数据缓存
        self.latest_color = None
        self.latest_depth = None
        self.color_sample = self.depth_sample = None
        self.batch_status = ''
        self.processing = False
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # 路径规划器（延迟初始化）
        self.planner = None
        
        # 线程锁
        self.lock = threading.Lock()
        self.operator_batch = OperatorBatch(self) if self.operator_mode else None
        
        self.get_logger().info('PathPlannerROS2Node 初始化完成')
        self.get_logger().info(f'订阅彩色图: {self.color_topic}')
        self.get_logger().info(f'订阅深度图: {self.depth_topic}')
        if self.batch_mode:
            self.get_logger().info('批量预览话题: /path_planner/batch_preview')
            if self.batch_execute and not self.operator_mode:
                self.get_logger().info('批量执行模式已启用。规划后需在确认窗口按 X 发布')
        else:
            self.get_logger().info(f'订阅点击点: {self.click_point_topic}')
            self.get_logger().info(f'订阅 SAM2 提示: {self.prompt_topic}')
        self.get_logger().info(f'交互模式: {self.interactive_mode}')
        
        if self.interactive_mode:
            self.get_logger().info('交互模式已启用，等待彩色图和深度图')
    def color_callback(self, msg):
        """彩色图像回调"""
        try:
            self.latest_color = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.color_sample = (self.latest_color, msg.header.stamp)
            self.get_logger().debug(f'收到彩色图像: {self.latest_color.shape}')
        except Exception as e:
            self.get_logger().error(f'处理彩色图像失败: {e}')
    
    def depth_callback(self, msg):
        """深度图像回调"""
        try:
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            if msg.encoding == '32FC1':
                depth = depth * 1000.0  # REP 118: float depth is in meters
            self.latest_depth = depth
            self.depth_sample = (depth, msg.header.stamp)
            self.get_logger().debug(f'收到深度图像: {self.latest_depth.shape}')
        except Exception as e:
            self.get_logger().error(f'处理深度图像失败: {e}')
    
    def click_callback(self, msg):
        """Preserve the single-foreground-point topic as an immediate request."""
        self.start_prompt_request(points=[(msg.point.x, msg.point.y)])

    def prompt_callback(self, msg):
        """Receive an atomic set of prompts for one object in the current RGB image."""
        try:
            prompts = json.loads(msg.data)
            if not isinstance(prompts, dict) or prompts.keys() - {'points', 'labels', 'bbox'}:
                raise ValueError('提示消息必须是包含 points、labels 或 bbox 的 JSON 对象')
            self.start_prompt_request(**prompts)
        except (ValueError, TypeError) as exc:
            self.get_logger().warn(f'无效的 SAM2 提示: {exc}')

    def start_prompt_request(self, points=None, labels=None, bbox=None):
        color, depth = self.latest_color, self.latest_depth
        if color is None or depth is None:
            self.get_logger().warn('图像数据尚未就绪，请等待...')
            return
        try:
            points, labels, bbox = validate_prompts(color.shape, points, labels, bbox)
        except (ValueError, TypeError, OverflowError) as exc:
            self.get_logger().warn(f'无效的 SAM2 提示: {exc}')
            return
        with self.lock:
            if self.processing:
                self.get_logger().warn('正在处理中，请稍后再试...')
                return
            self.processing = True
        thread = threading.Thread(
            target=self.process_pipeline,
            args=(color, depth),
            kwargs={'points': points, 'labels': labels, 'bbox': bbox},
        )
        try:
            thread.start()
        except RuntimeError as exc:
            with self.lock:
                self.processing = False
            self.get_logger().error(f'无法启动规划线程: {exc}')

    def interactive_loop(self):
        """Open a live preview once both image streams have arrived."""
        while rclpy.ok():
            if self.batch_mode:
                frame = self.latest_batch_frame()
                if frame is not None and self.process_batch(frame) is False:
                    return
                time.sleep(0.1)
                continue
            with self.lock:
                color, depth = self.latest_color, self.latest_depth
                ready = color is not None and depth is not None and not self.processing
                if ready:
                    self.processing = True
            if ready and self.process_pipeline(color, depth, interactive=True) is False:
                return
            time.sleep(0.1)

    def scan_settings(self):
        return ScanSettings(**{field.name: self.get_parameter(field.name).value
                              for field in fields(ScanSettings)})

    def configure_planner(self, settings=None):
        if settings is None:
            settings = self.scan_settings()
        if self.planner is None:
            self.planner = InteractiveSegmentationROS2(
                fx=self.get_parameter('fx').value, fy=self.get_parameter('fy').value,
                cx=self.get_parameter('cx').value, cy=self.get_parameter('cy').value,
                model_path=self.get_parameter('model_path').value,
                sam_device=settings.sam_device,
                sam_confidence=settings.sam_confidence,
                # Keep the projection convention paired with the hand-eye TF.
                image_horizontally_flipped=False,
            )
        planner = self.planner
        segmenter = planner.segmenter
        if (segmenter.device, segmenter.confidence) != (settings.sam_device, settings.sam_confidence):
            planner.segmenter = SamSegmenter(segmenter.model_path, device=settings.sam_device,
                                            confidence=settings.sam_confidence)
        planner.shrink_factor = settings.shrink_factor
        planner.safety_margin_mm = settings.mask_safety_margin_mm
        planner.min_mask_area_ratio = settings.mask_min_area_ratio
        planner.max_mask_area_ratio = settings.mask_max_area_ratio
        planner.min_depth_valid_ratio = settings.mask_min_depth_valid_ratio
        planner.path_generator.scan_mode = settings.scan_mode
        planner.path_generator.spacing = settings.spacing
        planner.interpolation_points = settings.interpolation_points
        planner.alternate_interpolation_points = settings.alternate_interpolation_points

    def process_pipeline(self, color, depth, *, points=None, labels=None, bbox=None,
                         interactive=False):
        try:
            self.configure_planner()
            self.planner.set_depth(depth)
            _, local_frames, _ = self.planner.process_pipeline(
                color_image=color, points=points, labels=labels, bbox=bbox,
                interactive=interactive, enable_visualization=self.enable_visualization,
                keep_running=rclpy.ok,
                latest_frame=self.latest_rgbd if interactive else None,
            )
            if self.planner.interactive_cancelled:
                return False
            if not local_frames:
                self.get_logger().warn('路径规划未生成有效位姿')
                return

            points_6d = self.planner.local_frames_to_scan_points()
            if not points_6d or not np.isfinite(points_6d).all():
                self.get_logger().warn('路径位姿为空或包含非有限数值')
                return
            if not rclpy.ok():
                return
            self.publish_3d_path(points_6d)
            self.publish_cartesian_path(points_6d)
            self.get_logger().info(f'路径规划完成: {len(points_6d)} 个 3D 位姿')
        except ValueError as exc:
            self.get_logger().warn(f'路径规划未完成: {exc}')
        except Exception as exc:
            self.get_logger().error(f'路径规划错误: {exc}')
        finally:
            with self.lock:
                self.processing = False

    def latest_rgbd(self):
        return self.latest_color, self.latest_depth

    def latest_batch_frame(self):
        color_sample, depth_sample = self.color_sample, self.depth_sample
        if color_sample is None or depth_sample is None:
            return None
        color, stamp = color_sample
        depth, depth_stamp = depth_sample
        skew_ms = abs(Time.from_msg(stamp).nanoseconds - Time.from_msg(depth_stamp).nanoseconds) / 1e6
        if skew_ms > self.batch_max_rgbd_skew_ms:
            self.get_logger().warn(f'等待时间接近的 RGB-D 帧，当前相差 {skew_ms:.1f} ms',
                                   throttle_duration_sec=5.0)
            return None
        return color, depth, stamp

    def process_batch(self, initial_frame):
        """Edit and plan a batch while keeping its acquisition frame and transform fixed."""
        settings = self.scan_settings()
        self.configure_planner(settings)
        prepared_frame = frozen_frame = None
        camera_to_base = None

        def freeze(frame):
            nonlocal frozen_frame, camera_to_base
            if frame is frozen_frame:
                return
            frozen_frame = frame
            camera_to_base = None
            stamp = Time.from_msg(frame[2])
            if stamp.nanoseconds == 0:
                self.get_logger().warn('图像没有时间戳，批量预览使用相机坐标系')
                return
            try:
                camera_to_base = self.tf_buffer.lookup_transform(
                    'arm2_cartesionbase_link', 'camera_color_frame', stamp,
                    timeout=rclpy.duration.Duration(seconds=0.25)
                )
            except TransformException:
                self.get_logger().warn('冻结帧没有对应的臂基座 TF，批量预览使用相机坐标系')

        def segment(frame, points, labels, bbox):
            nonlocal prepared_frame
            if frame is not prepared_frame:
                self.planner.original_image = frame[0]
                self.planner.set_depth(frame[1])
                prepared_frame = frame
            mask = self.planner.perform_segmentation(points, labels, bbox)
            return mask, self.planner.mask_quality_report

        selection = select_interactive_mask(
            initial_frame, segment, rclpy.ok, latest_frame=self.latest_batch_frame,
            batch=True, on_freeze=freeze, initial_status=self.batch_status,
        )
        if selection is None or not rclpy.ok():
            return False

        frame, objects = selection
        header = Header(
            stamp=frame[2],
            frame_id='arm2_cartesionbase_link' if camera_to_base else 'camera_color_frame',
        )
        results = []
        for selected in objects:
            if not rclpy.ok():
                return False
            try:
                self.planner.plan_selected_mask(selected.mask, save_artifacts=False)
                points = self.planner.local_frames_to_scan_points()
                if not points or not np.isfinite(points).all():
                    raise ValueError('未生成有效位姿')
                poses = [self.batch_pose(point, camera_to_base) for point in points]
                error = None
            except Exception as exc:
                poses, error = [], str(exc)
                self.get_logger().warn(f'物体 #{selected.object_id} 规划失败: {error}')
            results.append((selected, poses, error))

        if rclpy.ok():
            self.batch_preview_pub.publish(build_batch_markers(header, results))
            output = None
            try:
                output = save_batch_preview(header, results, camera_to_base)
                self.get_logger().info(f'批量结果已保存: {output}')
            except OSError as exc:
                self.get_logger().error(f'保存批量结果失败: {exc}')
            count = sum(bool(poses) for _, poses, _ in results)
            failures = ', '.join(f'#{obj.object_id}' for obj, _, error in results if error)
            self.batch_status = f'Last batch: {count}/{len(results)} paths'
            if failures:
                self.batch_status += f' | Failed {failures}; see terminal'
            self.get_logger().info(f'批量预览完成: {count}/{len(results)} 个物体，坐标系 {header.frame_id}')
            if self.batch_execute:
                self.review_and_publish_batch(header, results, frame[0], output, settings)

    def arm_feedback_callback(self, message):
        positions = joint_positions(message)
        if positions is not None:
            if self.operator_mode:
                stamp = Time.from_msg(message.header.stamp).nanoseconds
                age = (self.get_clock().now().nanoseconds - stamp) / 1e9
                if not stamp or not 0 <= age < .5:
                    return
            self.arm_feedback = (time.monotonic(), positions)
            if self.operator_batch is not None:
                self.operator_batch.observe_joints(positions)

    def current_arm_joints(self):
        feedback = self.arm_feedback
        if feedback is None or time.monotonic() - feedback[0] > 1.0:
            raise ValueError(f'{FEEDBACK_TOPIC} 没有最近一秒的有效关节反馈')
        return feedback[1]

    def review_and_publish_batch(self, header, results, image, output, settings):
        # Clear the preceding execution preview if this batch cannot be prepared.
        self.execution_preview_pub.publish(report_markers([]))
        try:
            if header.frame_id != BASE_LINK:
                raise ValueError('冻结图像时没有取得臂基座 TF，请等 TF 正常后重新规划')
            initial = self.current_arm_joints()
            if self.execution_model is None:
                self.execution_model = load_model()
            report, message = check_batch_route(self.execution_model, results, initial, settings=settings)
            groups = report['objects']
            self.execution_preview_pub.publish(report_markers(groups))
            if output is not None:
                try:
                    path = output / 'movl_batch.json'
                    write_report(path, report)
                    self.get_logger().info(f'批量执行检查已保存: {path}')
                except OSError as exc:
                    self.get_logger().warn(f'批量执行检查保存失败: {exc}')
            if groups[0]['status'] not in ('pass', 'warning'):
                failed = next(segment for segment in groups[0]['segments']
                              if segment['status'] == 'failed')
                codes = ', '.join(issue['code'] for issue in failed['issues'])
                raise ValueError(f"{failed['from_label']} → {failed['to_label']}: {codes}")
            if not confirm_route(image, report, len(message.poses), rclpy.ok) or not rclpy.ok():
                self.batch_status = 'Last batch: preview only'
                return

            verify_start(initial, self.current_arm_joints(), tolerance_deg=1.0)
            if self.cartesian_path_pub.get_subscription_count() == 0:
                raise ValueError(f'{self.output_cartesian_path_topic} 没有可用订阅者')
            message.header.stamp = self.get_clock().now().to_msg()
            self.cartesian_path_pub.publish(message)
            self.batch_status = f'Last batch: sent {len(message.poses)} MoveL goals'
            self.get_logger().info(f'已向 {self.output_cartesian_path_topic} 发布一次完整路线，'
                                   f'顺序 {report["object_order"]}，共 {len(message.poses)} 点')
        except Exception as exc:
            self.batch_status = 'Last batch: execution rejected; see terminal'
            self.get_logger().warn(f'批量路线未发布: {exc}')

    def batch_pose(self, point, camera_to_base):
        stamped = PoseStamped()
        stamped.pose.position.x, stamped.pose.position.y, stamped.pose.position.z = (
            float(value) / 1000.0 for value in point[:3]
        )
        orientation = stamped.pose.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = map(
            float, self.euler_to_quaternion(*point[3:])
        )
        if camera_to_base is not None:
            return do_transform_pose_stamped(stamped, camera_to_base).pose
        return stamped.pose

    def publish_3d_path(self, points_6d):
        """发布 3D 路径点 (PointCloud2)
        
        格式: [x, y, z, rx, ry, rz] - 位置和欧拉角
        """
        try:
            from sensor_msgs.msg import PointField
            import struct
            
            header = Header()
            header.stamp = self.get_clock().now().to_msg()
            header.frame_id = 'camera_color_frame'
            
                   # 尝试获取 TF 最新变换时间戳
            try:
                # 等待 TF 连接建立（若首次调用时缓冲区为空）
                if not self.tf_buffer.can_transform('arm2_cartesionbase_link', 'camera_color_frame', rclpy.time.Time()):
                    self.get_logger().info('等待 TF 变换 arm2_cartesionbase_link -> camera_color_frame ...')
                    if not self.tf_buffer.wait_for_transform(
                        'arm2_cartesionbase_link', 'camera_color_frame',
                        rclpy.time.Time(),
                        timeout=rclpy.duration.Duration(seconds=1.0)
                    ):
                        raise Exception("等待超时")

                transform = self.tf_buffer.lookup_transform(
                    'arm2_cartesionbase_link',
                    'camera_color_frame',
                    rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=0.1)
                )
                header.stamp = transform.header.stamp
                self.get_logger().debug('成功同步 TF 时间戳')
            except Exception as e:
                # 降级：使用全零时间戳
                self.get_logger().warn(f'TF 时间戳获取失败，使用零时间戳: {e}')
                header.stamp =  self.get_clock().now().to_msg()

            # 构建 PointCloud2 消息 - 3维数据 (只包含位置 xyz)
            cloud_msg = PointCloud2()
            cloud_msg.header = header
            cloud_msg.height = 1
            cloud_msg.width = len(points_6d)
            cloud_msg.is_dense = True
            cloud_msg.point_step = 24  # 6 floats * 4 bytes
            cloud_msg.row_step = cloud_msg.point_step * len(points_6d)

            # 定义字段 - 只包含位置
            cloud_msg.fields = [
                PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
                PointField(name='rx', offset=12, datatype=PointField.FLOAT32, count=1),
                PointField(name='ry', offset=16, datatype=PointField.FLOAT32, count=1),
                PointField(name='rz', offset=20, datatype=PointField.FLOAT32, count=1),
            ]

            # 打包数据（将位置从 mm 转换为 m，只取 xyz）
            buffer = []
            for p in points_6d:
                # p = [x, y, z, rx, ry, rz]
                # 转换：x, y, z 从 mm 转为 m；rx, ry, rz 保持弧度
                p_m = [p[0] / 1000.0, p[1] / 1000.0, p[2] / 1000.0, p[3], p[4], p[5]]
                buffer.append(struct.pack('ffffff', *p_m))
            cloud_msg.data = b''.join(buffer)
          
            self.path_3d_pub.publish(cloud_msg)
    
           
            
        except Exception as e:
            self.get_logger().error(f'发布 3D 路径失败: {e}')
    def publish_cartesian_path(self, points_6d):
        """发布笛卡尔路径 (PoseArray)
        
        格式: [x, y, z, rx, ry, rz] - 位置(米)和欧拉角(弧度)
        转换为 PoseArray，姿态使用四元数表示
        将点从相机坐标系转换到 arm2_cartesionbase_link 坐标系
        并补偿工具坐标系偏移，使 arm2_toolscan_link 到达目标点
        """
        try:
            # 获取 TF 变换: camera -> base
            transform_camera_to_base = self.tf_buffer.lookup_transform(
                'arm2_cartesionbase_link',
                'camera_color_frame',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1)
            )
           

          
            transform_tool_to_toolscan = self.tf_buffer.lookup_transform(
                'arm2_tool_link',   # target
                'arm2_toolscan_link',       # source
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1)
            )
           

            pose_array = PoseArray()
            pose_array.header.stamp = transform_camera_to_base.header.stamp
            pose_array.header.frame_id = 'arm2_cartesionbase_link'
           
         
            
            for idx, p in enumerate(points_6d):
                # p = [x, y, z, rx, ry, rz]
                # 位置从 mm 转换为 m
                x_m = p[0] / 1000.0
                y_m = p[1] / 1000.0
                z_m = p[2] / 1000.0
                rx = p[3]  # 弧度
                ry = p[4]  # 弧度
                rz = p[5]  # 弧度
                
                # 创建 PoseStamped 在相机坐标系下
                pose_stamped = PoseStamped()
                pose_stamped.header.frame_id = 'camera_color_frame'
                pose_stamped.header.stamp = transform_camera_to_base.header.stamp 
                pose_stamped.pose.position.x = float(x_m)
                pose_stamped.pose.position.y = float(y_m)
                pose_stamped.pose.position.z = float(z_m)
                
                # 欧拉角转四元数 (ZYX 顺序: rz -> ry -> rx)
                quaternion = self.euler_to_quaternion(rx, ry, rz)
                pose_stamped.pose.orientation.x = quaternion[0]
                pose_stamped.pose.orientation.y = quaternion[1]
                pose_stamped.pose.orientation.z = quaternion[2]
                pose_stamped.pose.orientation.w = quaternion[3]
                
                # 第1步: 变换到基座坐标系 (此时表示 toolscan 应该在基座坐标系下的目标位姿)
                pose_in_base = do_transform_pose_stamped(pose_stamped, transform_camera_to_base)
                
                # 第2步: 计算 tool_link 的目标位姿
              
                pose_for_tool_link = self.compose_poses_inverse(pose_in_base.pose, transform_tool_to_toolscan.transform)
                pose_array.poses.append(pose_for_tool_link)
            
            self.cartesian_path_pub.publish(pose_array)
            self.get_logger().info(f'发布笛卡尔路径: {len(pose_array.poses)} 个点 (PoseArray) 在 arm2_cartesionbase_link 坐标系下 (工具补偿已应用)')
            
        except Exception as e:
            self.get_logger().error(f'发布笛卡尔路径失败: {e}')
    def compose_poses_inverse(self, pose_result, transform_b):
        """位姿逆复合: pose_a = pose_result × inverse(transform_b)
        
        用于已知结果位姿和变换关系，求原始位姿。
        
        场景: 已知 toolscan 目标位姿 (pose_result) 和 tool->toolscan 的变换 (transform_b)，
             求 tool_link 应该在哪里 (pose_a)
        
        数学: T_result = T_a × T_b  =>  T_a = T_result × inverse(T_b)
        
        pose_result: 结果位姿 (Pose) - 在基座坐标系下
        transform_b: 从 pose_a 到 pose_result 的变换 (Transform)
        返回: pose_a (Pose) - 在基座坐标系下
        """
        # 提取 pose_result 的位置和旋转
        p_result = np.array([pose_result.position.x, pose_result.position.y, pose_result.position.z])
        q_result = np.array([pose_result.orientation.x, pose_result.orientation.y, 
                             pose_result.orientation.z, pose_result.orientation.w])
        
        # 提取 transform_b 的位置和旋转
        pb = np.array([transform_b.translation.x, transform_b.translation.y, transform_b.translation.z])
        qb = np.array([transform_b.rotation.x, transform_b.rotation.y, 
                       transform_b.rotation.z, transform_b.rotation.w])
        
        # 四元数转旋转矩阵
        def quat_to_matrix(q):
            x, y, z, w = q
            return np.array([
                [1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w)],
                [2*(x*y+z*w),   1-2*(x*x+z*z), 2*(y*z-x*w)],
                [2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)]
            ])
        
        # 四元数共轭 (逆旋转)
        def quat_conjugate(q):
            return np.array([-q[0], -q[1], -q[2], q[3]])
        
        # 四元数乘法
        def quat_multiply(q1, q2):
            w1, x1, y1, z1 = q1[3], q1[0], q1[1], q1[2]
            w2, x2, y2, z2 = q2[3], q2[0], q2[1], q2[2]
            w = w1*w2 - x1*x2 - y1*y2 - z1*z2
            x = w1*x2 + x1*w2 + y1*z2 - z1*y2
            y = w1*y2 - x1*z2 + y1*w2 + z1*x2
            z = w1*z2 + x1*y2 - y1*x2 + z1*w2
            return np.array([x, y, z, w])
        
        # 计算 inverse(T_b)
        # 旋转的逆 = 共轭
        qb_inv = quat_conjugate(qb)
        Rb = quat_to_matrix(qb)
        # 平移的逆 = -R^T * p
        pb_inv = -Rb.T @ pb
        
        # 计算 T_a = T_result × inverse(T_b)
        # 旋转: q_a = q_result × qb_inv
        q_a = quat_multiply(q_result, qb_inv)
        
        # 位置: p_a = R_result * pb_inv + p_result
        R_result = quat_to_matrix(q_result)
        p_a = R_result @ pb_inv + p_result
        
        # 构造结果 Pose
        result = Pose()
        result.position.x = p_a[0]
        result.position.y = p_a[1]
        result.position.z = p_a[2]
        result.orientation.x = q_a[0]
        result.orientation.y = q_a[1]
        result.orientation.z = q_a[2]
        result.orientation.w = q_a[3]
        
        return result
    def compose_poses(self, pose_a, transform_b):
        """位姿复合: pose_result = pose_a × transform_b
        
        pose_a: 在基座坐标系下的位姿 (Pose)
        transform_b: 从 pose_a 的坐标系到目标坐标系的变换 (Transform)
        返回: 复合后的位姿 (Pose)
        
        数学: T_result = T_a × T_b
        位置: p_result = R_a * p_b + p_a
        旋转: q_result = q_a × q_b (四元数乘法)
        """
        pb = np.array([transform_b.translation.x, transform_b.translation.y, transform_b.translation.z])
        pa = np.array([pose_a.position.x, pose_a.position.y, pose_a.position.z])
        qa = np.array([pose_a.orientation.x, pose_a.orientation.y, pose_a.orientation.z, pose_a.orientation.w])
        qb = np.array([transform_b.rotation.x, transform_b.rotation.y, transform_b.rotation.z, transform_b.rotation.w])
        
        # 四元数转旋转矩阵
        def quat_to_matrix(q):
            x, y, z, w = q
            return np.array([
                [1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w)],
                [2*(x*y+z*w),   1-2*(x*x+z*z), 2*(y*z-x*w)],
                [2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)]
            ])
        
        # 四元数乘法: q_result = qa × qb
        def quat_multiply(q1, q2):
            w1, x1, y1, z1 = q1[3], q1[0], q1[1], q1[2]
            w2, x2, y2, z2 = q2[3], q2[0], q2[1], q2[2]
            w = w1*w2 - x1*x2 - y1*y2 - z1*z2
            x = w1*x2 + x1*w2 + y1*z2 - z1*y2
            y = w1*y2 - x1*z2 + y1*w2 + z1*x2
            z = w1*z2 + x1*y2 - y1*x2 + z1*w2
            return np.array([x, y, z, w])
        
        # 旋转平移向量
        Ra = quat_to_matrix(qa)
        p_result = Ra @ pb + pa
        
        # 四元数乘法
        q_result = quat_multiply(qa, qb)
        
        # 构造结果 Pose
        result = Pose()
        result.position.x = p_result[0]
        result.position.y = p_result[1]
        result.position.z = p_result[2]
        result.orientation.x = q_result[0]
        result.orientation.y = q_result[1]
        result.orientation.z = q_result[2]
        result.orientation.w = q_result[3]
        
        return result
    def euler_to_quaternion(self, rx, ry, rz):
        """将欧拉角 (rx, ry, rz) 转换为四元数 [x, y, z, w]
        
        旋转顺序: ZYX (rz -> ry -> rx)
        """
        # 计算半角
        cx = np.cos(rx * 0.5)
        sx = np.sin(rx * 0.5)
        cy = np.cos(ry * 0.5)
        sy = np.sin(ry * 0.5)
        cz = np.cos(rz * 0.5)
        sz = np.sin(rz * 0.5)
        
        # ZYX 顺序的四元数
        w = cx * cy * cz + sx * sy * sz
        x = sx * cy * cz - cx * sy * sz
        y = cx * sy * cz + sx * cy * sz
        z = cx * cy * sz - sx * sy * cz
        
        return [x, y, z, w]
    
    def rotation_matrix_to_quaternion(self, R):
        """将 3x3 旋转矩阵转换为四元数 [x, y, z, w]"""
        # 使用标准转换公式
        trace = np.trace(R)
        
        if trace > 0:
            s = 0.5 / np.sqrt(trace + 1.0)
            w = 0.25 / s
            x = (R[2, 1] - R[1, 2]) * s
            y = (R[0, 2] - R[2, 0]) * s
            z = (R[1, 0] - R[0, 1]) * s
        elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
            w = (R[2, 1] - R[1, 2]) / s
            x = 0.25 * s
            y = (R[0, 1] + R[1, 0]) / s
            z = (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
            w = (R[0, 2] - R[2, 0]) / s
            x = (R[0, 1] + R[1, 0]) / s
            y = 0.25 * s
            z = (R[1, 2] + R[2, 1]) / s
        else:
            s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
            w = (R[1, 0] - R[0, 1]) / s
            x = (R[0, 2] + R[2, 0]) / s
            y = (R[1, 2] + R[2, 1]) / s
            z = 0.25 * s
        
        return [x, y, z, w]


def main(args=None):
    rclpy.init(args=args)
    node = PathPlannerROS2Node()
    ros_thread = None

    def spin():
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass

    try:
        if node.interactive_mode:
            # HighGUI and its Qt timers must be created and closed on the main thread.
            ros_thread = threading.Thread(target=spin)
            ros_thread.start()
            node.interactive_loop()
            while ros_thread.is_alive() and rclpy.ok():
                ros_thread.join(timeout=0.1)
        else:
            spin()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()
        if ros_thread is not None:
            ros_thread.join()
        node.destroy_node()


if __name__ == '__main__':
    main()
