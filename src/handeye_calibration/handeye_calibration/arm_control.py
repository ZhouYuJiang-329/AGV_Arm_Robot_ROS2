"""Finite manual joint and Cartesian steps through the existing SDK bridge; no MoveIt."""

from collections import deque
import math
import time

import numpy as np
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from scipy.spatial.transform import Rotation
from std_msgs.msg import Empty, Int32
from std_srvs.srv import SetBool
from arm_manual_interfaces.srv import JogJoint, JogCartesian, MoveTarget

JOINTS = [f'arm2_joint{i}' for i in range(1, 7)]


class JointFeedback:
    def __init__(self):
        self.positions = None
        self.stamp_ns = 0
        self.received_at = 0.0
        self.history = deque()
        self.settled_stamp_ns = None

    def reset(self):
        self.history.clear()
        self.settled_stamp_ns = None

    def update(self, message, now_ns, now=None):
        now = time.monotonic() if now is None else now
        try:
            if len(set(message.name)) != len(message.name):
                raise ValueError('duplicate joints')
            positions = np.array([message.position[message.name.index(name)] for name in JOINTS])
            stamp = Time.from_msg(message.header.stamp).nanoseconds
            if (not np.isfinite(positions).all() or not 0 <= (now_ns-stamp)/1e9 <= 0.5
                    or stamp <= self.stamp_ns):
                raise ValueError('invalid or out-of-order feedback')
        except (ValueError, IndexError):
            self.reset()
            return
        if now - self.received_at > 0.25:
            self.reset()
        self.positions, self.stamp_ns, self.received_at = positions, stamp, now
        self.history.append((stamp, positions.copy()))
        while len(self.history) > 1 and stamp - self.history[1][0] >= 500_000_000:
            self.history.popleft()
        stable = (stamp - self.history[0][0] >= 500_000_000 and
                  np.max(np.ptp(np.array([p for _, p in self.history]), axis=0)) < math.radians(0.05))
        if stable:
            if self.settled_stamp_ns is None:
                self.settled_stamp_ns = stamp
        else:
            self.settled_stamp_ns = None

    def fresh(self, now_ns, now=None):
        now = time.monotonic() if now is None else now
        return (self.positions is not None and 0 <= now-self.received_at <= 0.5
                and 0 <= (now_ns-self.stamp_ns)/1e9 <= 0.5)


class ArmControl:
    def __init__(self, node, heartbeat_available=True):
        self.node = node
        prefix = node.cfg['arm_service_prefix'].rstrip('/')
        self.enable_client = node.create_client(SetBool, prefix + '/enable')
        self.jog_client = node.create_client(JogJoint, prefix + '/jog')
        self.cartesian_client = node.create_client(JogCartesian, prefix + '/cartesian')
        self.target_client = node.create_client(MoveTarget, prefix + '/move_target')
        self.pose = None
        self.pose_stamp_ns = 0
        self._pose_at = 0.0
        self.pose_subscription = node.create_subscription(
            PoseStamped, prefix + '/tcp_pose', self.receive_pose, qos_profile_sensor_data)
        self.heartbeat_topic = prefix + '/heartbeat'
        self.heartbeat = None
        self.set_heartbeat_available(heartbeat_available)
        self.feedback = JointFeedback()
        self.power_state = None
        self._power_at = 0.0
        self.power_subscription = node.create_subscription(Int32, prefix + '/power_state', self.receive_power, 1)
        self.subscription = node.create_subscription(
            JointState, node.cfg['arm_feedback_topic'], self.receive, qos_profile_sensor_data)
        self.pending = {}
        self.enabled = False
        self.owned = False
        self.stopping = False
        self.target = None
        self.cartesian_target = None
        self.phase = '等待实际关节反馈'
        self.last_error = ''
        self._heartbeat_at = 0.0
        self._motion_at = 0.0
        self._motion_timeout = 30.0
        self._release_retry_at = 0.0
        self._unexpected_motion_at = None
        self._idle_reference = None

    def set_heartbeat_available(self, available):
        if available and self.heartbeat is None:
            self.heartbeat = self.node.create_publisher(Empty, self.heartbeat_topic, 1)
        elif not available and self.heartbeat is not None:
            self.node.destroy_publisher(self.heartbeat)
            self.heartbeat = None

    @property
    def busy(self):
        return bool(self.pending or self.target is not None or self.cartesian_target is not None or self.stopping)

    def now_ns(self):
        return self.node.get_clock().now().nanoseconds

    def receive(self, message):
        self.feedback.update(message, self.now_ns())

    def receive_pose(self, message):
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        p, q = message.pose.position, message.pose.orientation
        values = np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        if (message.header.frame_id != 'sdk_reference' or not np.isfinite(values).all()
                or not 0 <= (self.now_ns()-stamp)/1e9 <= 0.5
                or stamp <= self.pose_stamp_ns or abs(np.linalg.norm(values[3:])-1) > 0.01):
            return
        self.pose = values
        self.pose_stamp_ns = stamp
        self._pose_at = time.monotonic()

    def pose_fresh(self):
        return (self.pose is not None and time.monotonic()-self._pose_at <= 0.5
                and 0 <= (self.now_ns()-self.pose_stamp_ns)/1e9 <= 0.5)

    def jog_cartesian(self, axis, frame, delta, linear_speed, angular_speed):
        if not self.enabled or not self.owned or not self.stationary() or not self.pose_fresh():
            raise ValueError('请使能并等待实际关节停稳及有效的SDK TCP位姿')
        if (axis not in range(6) or frame not in (0, 1) or not math.isfinite(delta)
                or not 1e-7 <= abs(delta) <= (0.005 if axis < 3 else math.radians(2))+1e-10
                or not math.isfinite(linear_speed) or not 0.0001 <= linear_speed <= 0.3
                or not math.isfinite(angular_speed)
                or not math.radians(0.1) <= angular_speed <= math.radians(90)):
            raise ValueError('笛卡尔步长或速度超出允许范围')
        if not self.cartesian_client.service_is_ready():
            raise ValueError('笛卡尔服务不可用，请使用新版驱动')
        request = JogCartesian.Request(axis=axis, frame=frame, delta=float(delta),
            linear_speed_m_s=float(linear_speed), angular_speed_rad_s=float(angular_speed))
        self.node.get_logger().info(f'提交笛卡尔单步：axis={axis}, frame={frame}, delta={delta}, linear_speed={linear_speed}, angular_speed={angular_speed}')
        self.pending['cartesian'] = (self.cartesian_client.call_async(request), time.monotonic())
        self.feedback.reset()
        self.phase = '笛卡尔步进等待确认'
        self._motion_at = time.monotonic()

    def receive_power(self, message):
        self.power_state = message.data
        self._power_at = time.monotonic()

    def stationary(self):
        return (not self.busy and self.feedback.fresh(self.now_ns())
                and self.feedback.settled_stamp_ns is not None)

    def set_enabled(self, enabled):
        if not enabled:
            self.stop()
            return
        if self.busy or not self.stationary():
            raise ValueError('请先等待有效的实际关节反馈连续停稳0.5秒')
        if not self.enable_client.service_is_ready() or not self.jog_client.service_is_ready():
            raise ValueError('机械臂手动控制服务未启动')
        self.last_error = ''
        self.enabled = True
        self.phase = '正在申请手动控制'
        self.pending['enable'] = (self.enable_client.call_async(SetBool.Request(data=True)), time.monotonic())

    def jog(self, index, delta, speed):
        if not self.enabled or not self.owned or not self.stationary():
            raise ValueError('请使能手动控制并等待机械臂停稳；一次只允许一个步进')
        if (index not in range(6) or not math.isfinite(delta) or not 0 < abs(delta) <= math.radians(5)+1e-10
                or not math.isfinite(speed) or not 0.01 <= speed <= 1.0):
            raise ValueError('步长最多5°，速度比例1%至100%')
        target = self.feedback.positions.copy()
        target[index] += delta
        if np.max(np.abs(target)) > 3.0:
            raise ValueError('目标超出工程arm2限位[-3,3]rad')
        if not self.jog_client.service_is_ready():
            raise ValueError('机械臂步进服务不可用')
        request = JogJoint.Request(joint_index=index, delta_radians=float(delta), speed_scale=float(speed))
        self.node.get_logger().info(f'提交关节单步：J{index+1}, delta_rad={delta}, speed_scale={speed}')
        self.pending['jog'] = (self.jog_client.call_async(request), time.monotonic())
        self.feedback.reset()
        self.phase = '步进指令等待确认'
        self._motion_at = time.monotonic()

    def move_target(self, cartesian, target, speed):
        if not self.enabled or not self.owned or not self.stationary():
            raise ValueError('请先使能手动控制并等待机械臂停稳')
        if cartesian and not self.pose_fresh():
            raise ValueError('缺少有效的 SDK TCP 反馈')
        values = np.asarray(target, dtype=float)
        if values.shape != (6,) or not np.isfinite(values).all() or not 0.01 <= speed <= 1.0:
            raise ValueError('需要六个有限目标值及 1% 至 100% 的速度倍率')
        if not cartesian and np.max(np.abs(values)) > 3.0:
            raise ValueError('关节目标超出工程 arm2 限位')
        if not self.target_client.service_is_ready():
            raise ValueError('绝对目标服务不可用，请使用新版驱动')
        operation = 'target_tcp' if cartesian else 'target_joint'
        request = MoveTarget.Request(cartesian=cartesian, target=values.tolist(), speed_scale=float(speed))
        self.pending[operation] = (self.target_client.call_async(request), time.monotonic())
        self.feedback.reset()
        self.phase = '绝对目标等待驱动确认'
        self._motion_at = time.monotonic()

    def stop(self):
        self.enabled = False
        if not self.owned and not self.busy:
            self.phase = '手动控制未使能'
            return
        self.stopping = True
        self.target = None
        self.cartesian_target = None
        self.phase = '停止请求中，等待驱动确认和实际停稳'
        self.feedback.reset()
        # Stop heartbeats immediately: the driver also stops on a 1s lease expiry.
        if 'release' not in self.pending and self.enable_client.service_is_ready():
            self._release_retry_at = time.monotonic() + 1.0
            try:
                self.pending['release'] = (
                    self.enable_client.call_async(SetBool.Request(data=False)), time.monotonic())
            except Exception as exc:
                self.phase = '停止请求未确认：' + str(exc)

    def poll(self):
        now = time.monotonic()
        if self.stopping and self.owned and 'release' not in self.pending and now >= self._release_retry_at:
            self.stop()
        if self.enabled and now-self._heartbeat_at >= 0.2:
            self.heartbeat.publish(Empty())
            self._heartbeat_at = now
        for operation, (future, started) in list(self.pending.items()):
            if not future.done():
                if now-started > 5:
                    self.phase = '控制请求超过5秒未确认；请检查实机，必要时使用实体急停'
                    if self.enabled:
                        self.stop()
                continue
            del self.pending[operation]
            try:
                response = future.result()
                if response is None:
                    raise RuntimeError('没有驱动响应')
                self.phase = response.message
                self.node.get_logger().info(f'驱动响应：{operation}, success={response.success}, message={response.message}')
                if not response.success:
                    self.last_error = response.message or '驱动拒绝控制请求（未提供原因）'
                    self.node.get_logger().error(operation + ': ' + self.last_error)
                if operation == 'enable':
                    self.owned = bool(response.success)
                    if not response.success:
                        self.enabled = False
                    elif not self.enabled:
                        self.stop()  # An enable acknowledgement may arrive after Stop.
                elif operation in ('jog', 'cartesian', 'target_joint', 'target_tcp'):
                    if response.success and self.enabled:
                        absolute = operation.startswith('target_')
                        values = (response.target if absolute else response.target_positions
                                  if operation == 'jog' else response.target_pose)
                        target = np.asarray(values, dtype=float)
                        if target.shape != (6,) or not np.isfinite(target).all():
                            raise ValueError('驱动返回的目标位置非法')
                        if operation in ('jog', 'target_joint'):
                            self.target = target
                        else:
                            self.cartesian_target = target
                        self.phase = '运动中，等待实际反馈到位'
                        self._motion_timeout = 120.0 if absolute else 30.0
                    elif response.success:
                        self.stop()  # Never replay a late acknowledgement as a new motion.
                    else:
                        self.stop()
                elif operation == 'release':
                    if response.success:
                        self.owned = False
                        self.feedback.reset()
                    else:
                        self.phase = '停止未确认：' + response.message
            except Exception as exc:
                self.last_error = str(exc)
                self.node.get_logger().error(operation + ': ' + self.last_error)
                self.phase = str(exc)
                self.stop()
        settled = (self.feedback.fresh(self.now_ns()) and self.feedback.settled_stamp_ns is not None)
        if self.stopping and not self.pending and not self.owned and settled:
            self.stopping = False
            self.phase = '已确认停稳，手动控制已释放'
        if self.target is not None and settled:
            if np.max(np.abs(self.feedback.positions-self.target)) < math.radians(0.1):
                self.target = None
                self.phase = '关节目标已到位，已停稳'
        if self.cartesian_target is not None and settled and self.pose_fresh():
            target = self.cartesian_target
            rotation_error = (Rotation.from_euler('xyz', target[3:]).inv()
                              * Rotation.from_quat(self.pose[3:])).magnitude()
            if (np.linalg.norm(self.pose[:3]-target[:3]) < 0.0001 and rotation_error < 0.0005
                    and self.pose_stamp_ns >= self.feedback.settled_stamp_ns):
                self.cartesian_target = None
                self.phase = 'TCP 目标已到位，已停稳'
        moving = self.target is not None or self.cartesian_target is not None
        if moving and (now-self._motion_at > self._motion_timeout or not self.feedback.fresh(self.now_ns())
                       or (self.cartesian_target is not None and not self.pose_fresh())):
            self.stop()
            self.phase = '运动反馈丢失或到位超时，已请求停止'

        fresh = self.feedback.fresh(self.now_ns())
        if self.enabled and self.owned and not self.busy and fresh:
            if self._idle_reference is None:
                self._idle_reference = self.feedback.positions.copy()
            drift = np.abs(self.feedback.positions-self._idle_reference)
            if self.feedback.settled_stamp_ns is None:
                if self._unexpected_motion_at is None:
                    self._unexpected_motion_at = now
            else:
                self._unexpected_motion_at = None
            unstable = self._unexpected_motion_at is not None and now-self._unexpected_motion_at > 1.0
            if np.max(drift) > math.radians(0.05) or unstable:
                index = int(np.argmax(drift))
                reason = (f'没有运动请求时J{index+1}反馈仍变化，已请求停止并释放控制'
                          if np.max(drift) > math.radians(0.05)
                          else self.feedback_motion_text()+'；无运动请求，已请求停止并释放控制')
                self.stop()
                self.last_error = reason
                self.node.get_logger().error(reason)
        else:
            self._idle_reference = None
            self._unexpected_motion_at = None

    def feedback_motion_text(self):
        history = self.feedback.history
        if len(history) < 2:
            return '等待实际关节连续停稳0.5秒'
        span = np.degrees(np.ptp(np.asarray([p for _, p in history]), axis=0))
        index = int(np.argmax(span))
        if span[index] < 0.05:
            return '等待实际关节连续停稳0.5秒'
        return f'J{index+1}关节反馈仍在变化（窗口变化{span[index]:.3f}°）'

    def assert_capture_ready(self, stamp_ns):
        if not self.stationary():
            raise ValueError('机械臂运动中、反馈过期或尚未连续停稳0.5秒，不能采样')
        if stamp_ns < self.feedback.settled_stamp_ns:
            raise ValueError('图像早于机械臂停稳时刻，请等待新图像')

    def snapshot(self):
        fresh = self.feedback.fresh(self.now_ns())
        message = self.phase
        if self.phase == '等待实际关节反馈' and fresh:
            message = '已停稳，尚未使能手动控制' if self.stationary() else '关节反馈已连接，等待停稳'
        if not fresh:
            message = '实际关节反馈过期，无法确认停稳'
        elif self.feedback.settled_stamp_ns is None and not self.busy:
            message = self.feedback_motion_text()
            if not self.owned:
                message = '手动控制已释放 · ' + message
        if self.last_error:
            message = self.last_error + ' · ' + message
        power = self.power_state if time.monotonic()-self._power_at < 0.5 else None
        if power is not None:
            message += ' · ' + {0: '已上电', 1: '未上电（勾选使能后上电）',
                                2: '实体急停', 3: '安全门打开'}.get(power, '电源状态未知')
        sdk_pose_text = 'SDK TCP：等待实际位姿'
        sdk_pose_display = None
        if self.pose_fresh():
            xyz = self.pose[:3]*1000
            rpy = Rotation.from_quat(self.pose[3:]).as_euler('xyz', degrees=True)
            sdk_pose_display = [*xyz.tolist(), *rpy.tolist()]
            sdk_pose_text = ('SDK TCP / SDK工件参考系\n'
                f'XYZ: {xyz[0]:.2f}, {xyz[1]:.2f}, {xyz[2]:.2f} mm\n'
                f'RPY: {rpy[0]:.2f}, {rpy[1]:.2f}, {rpy[2]:.2f} °')
        return {
            'cartesian_ready': self.pose_fresh() and self.cartesian_client.service_is_ready(),
            'sdk_pose_text': sdk_pose_text,
            'sdk_pose_display': sdk_pose_display,
            'target_ready': self.target_client.service_is_ready(),
            'last_error': self.last_error,
            'power_state': power,
            'enabled': self.enabled, 'owned': self.owned, 'busy': self.busy,
            'fresh': fresh, 'stationary': self.stationary(),
            'services_ready': self.enable_client.service_is_ready() and self.jog_client.service_is_ready(),
            'positions_deg': np.degrees(self.feedback.positions).tolist() if fresh else None,
            'message': message,
        }
