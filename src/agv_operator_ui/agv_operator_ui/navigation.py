"""Map coordinates and ROS actions for planning previews and point-to-point navigation."""
from dataclasses import dataclass
import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Header
from tf2_ros import TransformException


def yaw_of(quaternion):
    x, y, z, w = quaternion
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


@dataclass(frozen=True)
class MapGrid:
    width: int
    height: int
    resolution: float
    origin: tuple
    cells: bytes

    @classmethod
    def from_message(cls, message):
        info = message.info
        p, q = info.origin.position, info.origin.orientation
        origin = (p.x, p.y, yaw_of((q.x, q.y, q.z, q.w)))
        if (info.width <= 0 or info.height <= 0 or info.resolution <= 0
                or not all(map(math.isfinite, (*origin, info.resolution)))
                or len(message.data) != info.width * info.height):
            raise ValueError('地图尺寸或分辨率无效')
        return cls(info.width, info.height, info.resolution, origin, message.data.tobytes())

    def to_world(self, u, v):
        ox, oy, yaw = self.origin
        x, y = u * self.resolution, (self.height - v) * self.resolution
        return (ox + math.cos(yaw)*x - math.sin(yaw)*y,
                oy + math.sin(yaw)*x + math.cos(yaw)*y)

    def to_image(self, x, y):
        ox, oy, yaw = self.origin
        dx, dy = x - ox, y - oy
        return ((math.cos(yaw)*dx + math.sin(yaw)*dy) / self.resolution,
                self.height - (-math.sin(yaw)*dx + math.cos(yaw)*dy) / self.resolution)

    def free_at(self, x, y):
        u, v = self.to_image(x, y)
        col, row = math.floor(u), math.floor(self.height - v)
        if not (0 <= col < self.width and 0 <= row < self.height):
            return False
        return self.cells[row*self.width + col] < 50


def stamped_pose(node, frame, coordinates):
    x, y, yaw = coordinates
    pose = PoseStamped()
    pose.header.frame_id = frame
    pose.header.stamp = node.get_clock().now().to_msg()
    pose.pose.position.x, pose.pose.position.y = x, y
    pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
    return pose


class Navigation:
    def __init__(self, node, buffer, config):
        self.node, self.buffer, self.config = node, buffer, config
        self.frame = config['map_frame']
        self.grid = None
        self.map_version = 0
        self.robot = None
        self.tf_stamp = 0
        self.tf_at = 0.
        self.heartbeat_at = 0.
        self.guard_ready = False
        self.lifecycle_state = None
        self.lifecycle_at = 0.
        self.lifecycle_checked_at = 0.
        self.lifecycle_pending = None
        self.execute = False
        self.goal = None
        self.goal_stamp = 0
        self.goal_map_version = 0
        self.path = ()
        self.detail = ''
        self.finish_sequence = 0
        self.outcome = None
        self.arrived_at = 0.
        self.remaining = None
        self.request_kind = None
        self.handle = None
        self.cancel_requested = False
        self.client = ActionClient(node, NavigateToPose, config['navigation_action'])
        self.planner = ActionClient(node, ComputePathToPose, config['planning_action'])
        self.lifecycle = node.create_client(GetState, config['navigation_lifecycle_service'])
        node.create_subscription(OccupancyGrid, config['map_topic'], self.receive_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(Path, config['navigation_path_topic'], self.receive_path, 1)
        node.create_subscription(Header, '/navigation/execution_heartbeat', self.heartbeat, 1)

    @property
    def busy(self):
        return self.request_kind is not None

    def receive_map(self, message):
        try:
            if message.header.frame_id != self.frame:
                raise ValueError('地图坐标系与上位机配置不匹配')
            grid = MapGrid.from_message(message)
        except ValueError as error:
            grid = None
            self.disarm(str(error))
        if grid != self.grid:
            if self.grid is not None and grid is not None:
                self.disarm('地图已变化，请重新允许导航')
            self.cancel()
            self.grid = grid
            self.map_version += 1
            self.goal = None
            self.path = ()

    def heartbeat(self, message):
        if message.frame_id == 'navigation_execution_gate' and self.node.stamp_fresh(message.stamp):
            self.heartbeat_at = time.monotonic()

    def guard(self, status):
        fields = {field.key: field.value for field in status.values}
        self.guard_ready = (fields.get('controller_connected') == 'true'
                            and fields.get('motion_enabled') == 'true'
                            and fields.get('state') in {'Ready', 'Active', 'CommandedStop'})

    def receive_path(self, message):
        if (self.request_kind == 'navigate' and message.header.frame_id == self.frame
                and Time.from_msg(message.header.stamp).nanoseconds >= self.goal_stamp):
            self.path = self.path_points(message)

    @staticmethod
    def path_points(message):
        return tuple((p.pose.position.x, p.pose.position.y) for p in message.poses)

    def update_pose(self, now):
        self.robot = None
        try:
            msg = self.buffer.lookup_transform(self.frame, self.config['base_frame'], Time())
        except TransformException:
            return
        if not self.node.stamp_fresh(msg.header.stamp):
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp != self.tf_stamp:
            self.tf_stamp, self.tf_at = stamp, now
        if now - self.tf_at > self.config['feedback_timeout']:
            return
        p, q = msg.transform.translation, msg.transform.rotation
        self.robot = (p.x, p.y, yaw_of((q.x, q.y, q.z, q.w)))

    def update_lifecycle(self, now):
        if self.lifecycle_pending is not None:
            if self.lifecycle_pending.done():
                future, self.lifecycle_pending = self.lifecycle_pending, None
                try:
                    self.lifecycle_state = future.result().current_state.id
                    self.lifecycle_at = now
                except Exception:
                    self.lifecycle_state = None
            elif now - self.lifecycle_checked_at > 1.:
                self.lifecycle.remove_pending_request(self.lifecycle_pending)
                self.lifecycle_pending = None
                self.lifecycle_state = None
        if (self.lifecycle_pending is None and now - self.lifecycle_checked_at > .4
                and self.lifecycle.service_is_ready()):
            self.lifecycle_checked_at = now
            self.lifecycle_pending = self.lifecycle.call_async(GetState.Request())

    def reason(self, now, names):
        if self.grid is None or self.node.count_publishers(self.config['map_topic']) == 0:
            return '等待地图'
        if self.robot is None:
            return '等待有效的 AGV 地图定位'
        if {'operator_manual_agv_gate', 'robot_move_node', 'universal_robot_driver',
            'controller_manager', 'agv_hardware'}.intersection(names):
            return '请先结束 AGV 手动链路或冲突的控制器'
        if (not self.client.server_is_ready() or self.lifecycle_state != State.PRIMARY_STATE_ACTIVE
                or now - self.lifecycle_at > 1.25):
            return '等待 Nav2 执行节点激活'
        if 'agv_navigation_execution_gate' in names:
            diagnostics = self.node.agv_diagnostics
            publishers = self.node.get_publishers_info_by_topic('/navigation/execution_heartbeat')
            if ([pub.node_name for pub in publishers] != ['agv_navigation_execution_gate']
                    or 'navigation_guard' not in names or not self.guard_ready
                    or now - self.heartbeat_at > .4 or not diagnostics
                    or now - diagnostics[0] > .5):
                return '等待真车导航执行门禁和底盘守卫就绪'
        elif not self.config['use_sim_time'] or 'navigation_guard' in names:
            return '等待真车导航执行门禁'
        return ''

    def update(self, now, names):
        self.update_pose(now)
        self.update_lifecycle(now)
        reason = self.reason(now, names)
        if self.execute and reason:
            self.disarm(reason)
        preview_ready = (self.grid is not None and self.robot is not None
                         and self.node.count_publishers(self.config['map_topic']) > 0
                         and self.planner.server_is_ready())
        return {'grid': self.grid, 'version': self.map_version, 'robot': self.robot,
                'path': self.path, 'goal': self.goal, 'execute': self.execute,
                'reason': reason, 'preview_ready': preview_ready, 'busy': self.busy,
                'navigating': self.request_kind == 'navigate',
                'finish_sequence': self.finish_sequence, 'outcome': self.outcome,
                'detail': self.detail, 'remaining': self.remaining}

    def set_execute(self, enabled):
        if not enabled:
            self.disarm('已返回规划预览')
            return
        now = time.monotonic()
        self.update_pose(now)
        self.detail = self.reason(now, set(self.node.get_node_names()))
        self.execute = not self.detail

    def disarm(self, reason):
        self.execute = False
        self.detail = reason
        if self.request_kind == 'navigate':
            self.cancel()

    def select(self, x, y, yaw, version, execute):
        if self.busy or version != self.map_version or execute != self.execute:
            return
        if (self.grid is None or not self.node.count_publishers(self.config['map_topic'])
                or not all(map(math.isfinite, (x, y))) or not self.grid.free_at(x, y)):
            self.detail = '请在地图的已知空闲区域选点'
            return
        now = time.monotonic()
        self.update_pose(now)
        if self.robot is None:
            self.detail = '等待有效的 AGV 地图定位'
            return
        if yaw is None:
            yaw = self.robot[2]
        if not math.isfinite(yaw):
            return
        coordinates = (x, y, yaw)
        goal = stamped_pose(self.node, self.frame, coordinates)
        if execute:
            reason = self.reason(now, set(self.node.get_node_names()))
            if reason:
                self.disarm(reason)
                return
            request = NavigateToPose.Goal(pose=goal)
            client, kind = self.client, 'navigate'
        else:
            if not self.planner.server_is_ready():
                self.detail = '等待 Nav2 规划服务就绪'
                return
            request = ComputePathToPose.Goal(
                goal=goal, start=stamped_pose(self.node, self.frame, self.robot),
                use_start=True, planner_id=self.config['navigation_planner'])
            client, kind = self.planner, 'preview'
        self.goal, self.path, self.remaining = coordinates, (), None
        self.outcome = None
        self.request_kind = kind
        self.cancel_requested = False
        self.goal_stamp = Time.from_msg(goal.header.stamp).nanoseconds
        self.goal_map_version = self.map_version
        self.detail = '正在提交导航目标…' if execute else '正在计算预览路径…'
        try:
            client.send_goal_async(request, feedback_callback=self.feedback if execute else None
                                   ).add_done_callback(self.accepted)
        except Exception as error:
            self.finish('发送目标失败：' + str(error))

    def accepted(self, future):
        try:
            handle = future.result()
            if not handle.accepted:
                self.finish('Nav2 拒绝目标')
                return
            self.handle = handle
            if self.cancel_requested:
                self.send_cancel()
            else:
                self.detail = '导航中' if self.request_kind == 'navigate' else '正在计算预览路径…'
            handle.get_result_async().add_done_callback(self.result)
        except Exception as error:
            self.finish('目标响应失败：' + str(error))

    def feedback(self, message):
        self.remaining = message.feedback.distance_remaining

    def cancel(self):
        if not self.busy or self.cancel_requested:
            return
        self.cancel_requested = True
        self.detail = '正在取消，等待 Nav2 确认…'
        if self.handle is not None:
            self.send_cancel()

    def send_cancel(self):
        try:
            handle = self.handle
            handle.cancel_goal_async().add_done_callback(lambda future: self.cancel_response(future, handle))
        except Exception as error:
            self.detail = '无法发送取消请求：' + str(error)
            self.cancel_requested = False

    def cancel_response(self, future, handle):
        if self.handle is not handle or not self.cancel_requested:
            return
        try:
            if not future.result().goals_canceling:
                self.detail = '取消尚未确认，等待任务结果'
                self.cancel_requested = False
        except Exception as error:
            self.detail = '取消响应失败：' + str(error)
            self.cancel_requested = False

    def result(self, future):
        try:
            response = future.result()
            result = response.result
            if self.goal_map_version != self.map_version:
                self.finish('地图已更新，旧目标结果已清除')
            elif response.status == GoalStatus.STATUS_CANCELED:
                self.finish('任务已取消')
            elif response.status == GoalStatus.STATUS_SUCCEEDED and not result.error_code:
                if self.request_kind == 'preview':
                    self.path = self.path_points(result.path)
                    self.finish('预览路径已生成' if self.path else '规划未返回可用路径')
                else:
                    self.finish('已到达目标', outcome='arrived')
            else:
                self.finish('任务失败：' + (result.error_msg or f'Nav2 错误码 {result.error_code}'))
        except Exception as error:
            self.finish('读取任务结果失败：' + str(error))

    def finish(self, message, outcome='ended'):
        self.detail = message
        if self.request_kind == 'navigate':
            self.finish_sequence += 1
            self.outcome = outcome
            if outcome == 'arrived':
                self.arrived_at = time.monotonic()
        self.request_kind = self.handle = self.remaining = None
        self.cancel_requested = False
