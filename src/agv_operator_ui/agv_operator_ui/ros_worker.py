"""ROS runs on one worker thread. The Qt thread reads a latest-value snapshot."""
import math
from queue import Empty, SimpleQueue
from threading import Lock
import time
from xml.etree import ElementTree

from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import Twist, TwistStamped, Vector3
from handeye_calibration.arm_control import ArmControl
from nav_msgs.msg import Odometry
from PyQt5.QtCore import QThread
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener

from .images import decode_image
from .manual_agv import ARMED, ENABLE, INPUT
from .navigation import Navigation
from .scan_planning import ScanPlanningRos

DEVICE_NODES = {
    '相机': {'astraS_camera', 'astraS_camera_node', 'camera_node'},
    '机械臂': {'agv_hardware_topic_node', 'controller_manager', 'robot_state_publisher'},
    'AGV': {'lidar_node', 'operator_manual_agv_gate', 'navigation_guard',
            'robot_move', 'robot_move_node', 'universal_robot_driver'},
}
CAMERA_STREAMS = {'color': 'RGB', 'depth': '深度'}


class OperatorRos(Node):
    def __init__(self, config):
        super().__init__('agv_operator_ui', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=config['use_sim_time'])])
        self.cfg = config
        self.arm = ArmControl(self, heartbeat_available=False)
        self.arm_requested = False
        self.buffer = Buffer(node=self)
        self.tf = TransformListener(self.buffer, self)
        self.navigation_ui = Navigation(self, self.buffer, config)
        self.scan_planning = ScanPlanningRos(self)
        self.bridge = CvBridge()
        self.raw_images = {}
        self.images = {}
        self.camera_readers = {}
        self.camera_policies = {}
        self.camera_reader_since = {}
        self.camera_retries = dict.fromkeys(CAMERA_STREAMS, 0)
        self.camera_publishers = dict.fromkeys(CAMERA_STREAMS, False)
        self.errors = {}
        self.description = ''
        self.links = []
        self.last_joints = 0.0
        self.last_model = {}
        self.odom = None
        self.last_odom = 0.0
        self.agv_state_time = 0.0
        self.agv_owned = False
        self.agv_requested = False
        self.agv_pending = None
        self.agv_pending_at = 0.0
        self.agv_diagnostics = None
        self.task_parked = None
        self.agv_client = self.create_client(SetBool, ENABLE)
        self.agv_publisher = self.create_publisher(TwistStamped, INPUT, 1)
        self.create_subscription(Bool, ARMED, self.agv_state, 1)
        self.create_subscription(DiagnosticArray, '/diagnostics', self.diagnostics, 10)
        self.create_subscription(Odometry, config['odom_topic'], self.receive_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(JointState, config['joint_topic'], self.receive_joints,
                                 qos_profile_sensor_data)
        self.create_subscription(String, config['description_topic'], self.receive_description,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for key in CAMERA_STREAMS:
            self.subscribe_camera(key, ReliabilityPolicy.RELIABLE)

    def subscribe_camera(self, key, policy):
        if old_reader := self.camera_readers.get(key):
            self.destroy_subscription(old_reader)
            self.raw_images.pop(key, None)
            self.images.pop(key, None)
            self.camera_retries[key] += 1
        self.camera_reader_since[key] = time.monotonic()
        self.camera_policies[key] = policy
        self.camera_readers[key] = self.create_subscription(
            Image, self.cfg[key + '_topic'], lambda message: self.receive_image(key, message),
            QoSProfile(depth=1, reliability=policy))

    def check_camera_streams(self, now, force=False):
        for key in CAMERA_STREAMS:
            publishers = self.get_publishers_info_by_topic(self.cfg[key + '_topic'])
            self.camera_publishers[key] = bool(publishers)
            policy = self.camera_policies[key]
            if publishers:
                policy = (ReliabilityPolicy.BEST_EFFORT if all(
                    endpoint.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT
                    for endpoint in publishers) else ReliabilityPolicy.RELIABLE)
            since = self.camera_reader_since[key]
            last = self.raw_images.get(key, (since,))[0]
            stalled = (bool(publishers) and now - last >= max(2.0, self.cfg['feedback_timeout'])
                       and (not self.camera_retries[key] or now - since >= 5.0))
            if force or policy != self.camera_policies[key] or stalled:
                self.subscribe_camera(key, policy)

    def receive_image(self, name, message):
        self.raw_images[name] = (time.monotonic(), message)

    def receive_description(self, message):
        try:
            root = ElementTree.fromstring(message.data)
            self.links = [link.attrib['name'] for link in root.findall('link')
                          if link.find('visual') is not None]
            self.description = message.data
            self.last_model = {}
        except (ElementTree.ParseError, KeyError) as error:
            self.errors['模型'] = str(error)

    def stamp_fresh(self, stamp):
        ns = Time.from_msg(stamp).nanoseconds
        age = (self.get_clock().now().nanoseconds - ns) / 1e9
        return ns > 0 and 0 <= age <= self.cfg['feedback_timeout']

    def receive_joints(self, message):
        if (self.stamp_fresh(message.header.stamp) and message.name and
                len(message.name) == len(message.position) and all(map(math.isfinite, message.position))):
            self.last_joints = time.monotonic()

    def receive_odom(self, message):
        twist = message.twist.twist
        values = (twist.linear.x, twist.linear.y, twist.angular.z)
        if self.stamp_fresh(message.header.stamp) and all(map(math.isfinite, values)):
            self.odom = values
            self.last_odom = time.monotonic()

    def agv_state(self, message):
        self.agv_state_time = time.monotonic()
        self.agv_owned = message.data

    def diagnostics(self, message):
        if self.stamp_fresh(message.header.stamp):
            for status in message.status:
                if status.name == '/navigation_guard':
                    self.agv_diagnostics = (time.monotonic(), status)
                    self.agv_diagnostic_stamp = message.header.stamp
                    self.navigation_ui.guard(status)

    def publish_velocity(self, values):
        x, y, w = values
        self.agv_publisher.publish(TwistStamped(
            header=Header(stamp=self.get_clock().now().to_msg()),
            twist=Twist(linear=Vector3(x=x, y=y), angular=Vector3(z=w))))

    def release_agv(self):
        previous = self.agv_requested
        self.agv_requested = False
        if previous:
            self.publish_velocity((0., 0., 0.))
            if self.agv_client.service_is_ready() and self.agv_pending is None:
                self.agv_client.call_async(SetBool.Request(data=False))

    def request_agv(self):
        if self.agv_pending is not None or not self.agv_client.service_is_ready():
            raise ValueError('AGV 手动服务未就绪')
        self.errors.pop('AGV', None)
        self.agv_pending = self.agv_client.call_async(SetBool.Request(data=True))
        self.agv_pending_at = time.monotonic()
        self.agv_requested = True

    def poll_agv(self, now, pulse):
        if self.agv_pending is not None and self.agv_pending.done():
            future, self.agv_pending = self.agv_pending, None
            try:
                response = future.result()
                if not response.success:
                    self.agv_requested = False
                    self.errors['AGV'] = response.message
                elif not self.agv_requested:
                    self.agv_client.call_async(SetBool.Request(data=False))
            except Exception as error:
                self.agv_requested = False
                self.errors['AGV'] = str(error)
        elif self.agv_pending is not None and now - self.agv_pending_at > 1.0:
            self.release_agv()
        if self.agv_requested:
            if (now - pulse[0] > 0.25 or not self.recent(self.last_odom, now)
                or (self.agv_pending is None and now - self.agv_pending_at > 0.35
                    and (not self.agv_owned or now - self.agv_state_time > 0.3))):
                self.release_agv()
            else:
                self.publish_velocity(pulse[1])

    def recent(self, timestamp, now):
        return timestamp > 0 and now - timestamp < self.cfg['feedback_timeout']

    def transform(self, root, link):
        try:
            message = self.buffer.lookup_transform(root, link, Time())
        except TransformException:
            return None
        stamp = message.header.stamp
        if (stamp.sec or stamp.nanosec) and not self.stamp_fresh(stamp):
            return None
        t, q = message.transform.translation, message.transform.rotation
        return ((t.x, t.y, t.z), (q.x, q.y, q.z, q.w))

    def model(self, now):
        base = self.cfg['base_frame']
        root = base
        identity = ((0., 0., 0.), (0., 0., 0., 1.))
        for key in ('map_frame', 'odom_frame'):
            candidate = self.cfg[key]
            if self.transform(candidate, base) is not None:
                root = candidate
                break
        poses = {link: pose for link in self.links if (pose := (
            identity if link == root else self.transform(root, link))) is not None}
        complete = bool(poses) and len(poses) == len(self.links)
        fresh = self.recent(self.last_joints, now) and complete
        if poses and (complete or not self.last_model or self.last_model['frame'] != root):
            self.last_model = {'frame': root, 'poses': poses}
        return dict(self.last_model, fresh=fresh)

    def snapshot(self, now):
        for key, (timestamp, message) in self.raw_images.items():
            if self.images.get(key, (None,))[0] == timestamp:
                continue
            try:
                image = decode_image(self.bridge, message, key == 'depth', self.cfg)
                self.errors.pop(key, None)
            except Exception as error:
                image = None
                self.errors[key] = str(error)
            self.images[key] = (timestamp, image)
        names = set(self.get_node_names())
        arm = self.arm.snapshot()
        arm['exclusive'] = self.arm_exclusive()
        image_views = {key: image if self.recent(stamp, now) else None
                       for key, (stamp, image) in self.images.items()}
        present = {device: bool(device_names & names)
                   for device, device_names in DEVICE_NODES.items()}
        present['相机'] |= any(self.count_publishers(self.cfg[key + '_topic']) for key in ('color', 'depth'))
        present['AGV'] |= self.cfg['odom_node'] in names
        present['机械臂'] |= bool(self.count_publishers(self.cfg['arm_feedback_topic']))
        ready = {'相机': all(image_views.get(key) is not None for key in ('color', 'depth')),
                 '机械臂': arm['fresh'] and arm['services_ready'],
                 'AGV': self.recent(self.last_odom, now)}
        nav_active = bool(names.intersection({'controller_server', 'bt_navigator'}))
        errors = dict(self.errors)
        if arm['last_error']:
            errors['机械臂'] = arm['last_error']
        guard_state = ''
        if self.agv_diagnostics and self.recent(self.agv_diagnostics[0], now):
            status = self.agv_diagnostics[1]
            guard_state = status.message
            if status.level >= DiagnosticStatus.ERROR:
                errors['AGV 守卫'] = guard_state
        camera_streams = {key: {'publisher': self.camera_publishers[key],
                                'age': now - self.raw_images[key][0] if key in self.raw_images else None,
                                'retries': self.camera_retries[key], 'error': self.errors.get(key)}
                          for key in CAMERA_STREAMS}
        return {'present': present, 'ready': ready, 'arm': arm, 'images': image_views,
                'camera_streams': camera_streams,
                'task_graph': names, 'task_stopped': self.task_stop_confirmed(now),
                'task_parked': self.task_parked,
                'arm_handoff': self.arm.heartbeat is None and not self.arm.busy,
                'errors': errors, 'model': self.model(now), 'description': self.description,
                'guard_state': guard_state,
                'navigation_ui': self.navigation_ui.update(now, names),
                'scan_planning': self.scan_planning.snapshot(),
                'planner_running': 'pathplanner_ros2_node' in names,
                'odom': self.odom if ready['AGV'] else None, 'navigation': nav_active,
                'agv_available': (self.agv_client.service_is_ready() and
                                  now - self.agv_state_time < 0.3 and not nav_active),
                'agv_owned': self.agv_owned and self.agv_requested,
                'agv_pending': self.agv_requested and not self.agv_owned}

    def arm_exclusive(self):
        return (self.arm_requested and self.arm.heartbeat is not None and
                self.count_publishers(self.arm.heartbeat_topic) == 1 and
                self.count_services(self.cfg['arm_service_prefix'].rstrip('/') + '/enable') == 1)

    def sync_arm_route(self):
        if not (self.arm.busy or self.arm.enabled or self.arm.owned):
            self.arm.set_heartbeat_available(self.arm_requested)

    def task_stop_confirmed(self, now):
        if self.agv_diagnostics is None:
            return False
        stamp, guard = self.agv_diagnostics
        fields = {field.key: field.value for field in guard.values}
        return (self.navigation_ui.outcome == 'arrived' and not self.navigation_ui.busy
                and stamp >= self.navigation_ui.arrived_at and now - stamp < .35
                and self.navigation_ui.guard_ready
                and now - self.navigation_ui.heartbeat_at < .4
                and self.stamp_fresh(self.agv_diagnostic_stamp)
                and fields.get('stopped_confirmed') == 'true'
                and fields.get('controller_connected') == 'true'
                and (fields.get('state') == 'Ready' or (fields.get('state') == 'CommandedStop'
                     and fields.get('zero_ack') == 'true')))

    def command(self, name, args):
        if name == 'camera_resubscribe':
            self.check_camera_streams(time.monotonic(), force=True)
            return
        if self.scan_planning.moving and (name in {'arm_enable', 'jog', 'cartesian', 'arm_target', 'agv_enable'}
                or name == 'navigation_enable' and args[0]
                or name == 'arm_route' and args[0]):
            raise ValueError('机械臂正在执行批量轨迹')
        if name == 'arm_route':
            self.arm_requested = args[0]
            if not self.arm_requested and (self.arm.enabled or self.arm.owned or self.arm.busy):
                self.arm.stop()
        elif name == 'arm_stop':
            self.arm.stop()
        elif name == 'agv_stop':
            self.release_agv()
        elif name == 'agv_enable':
            self.request_agv()
        elif name == 'navigation_enable':
            self.navigation_ui.set_execute(*args)
        elif name == 'navigation_select':
            self.navigation_ui.select(*args)
        elif name == 'navigation_cancel':
            self.navigation_ui.cancel()
        elif name == 'task_park':
            if args[0] == self.navigation_ui.finish_sequence and self.task_stop_confirmed(time.monotonic()):
                self.navigation_ui.disarm('已确认底盘停稳，准备交接扫描')
                self.task_parked = self.navigation_ui.finish_sequence
        elif name == 'scan_command':
            if args[0] == 'execute' and (self.arm.busy or self.arm.enabled or self.arm.owned
                                        or self.agv_requested or self.navigation_ui.busy):
                raise ValueError('请先停止机械臂手动控制、AGV 手动控制和导航任务')
            self.scan_planning.command(*args)
        else:
            if not self.arm_exclusive():
                raise ValueError('检测到多个机械臂控制客户端或服务')
            if name == 'arm_enable':
                self.arm.set_enabled(True)
            elif name == 'jog':
                self.arm.jog(*args)
            elif name == 'cartesian':
                self.arm.jog_cartesian(*args)
            elif name == 'arm_target':
                prefix = self.cfg['arm_service_prefix'].rstrip('/')
                if self.count_services(prefix + '/move_target') != 1:
                    raise ValueError('需要唯一的机械臂绝对目标服务')
                self.arm.move_target(*args)


class RosWorker(QThread):
    def __init__(self, config):
        super().__init__()
        self.config = config
        self.commands = SimpleQueue()
        self.lock = Lock()
        self.latest = {}
        self.pulse = (0.0, (0., 0., 0.))

    def update_input(self, velocity):
        with self.lock:
            self.pulse = (time.monotonic(), velocity)

    def latest_snapshot(self):
        with self.lock:
            return self.latest

    def run(self):
        node = executor = None
        try:
            node = OperatorRos(self.config)
            executor = SingleThreadedExecutor()
            executor.add_node(node)
            last_frame = 0.0
            last_camera_check = 0.0
            shutting_down = None
            while rclpy.ok():
                if self.isInterruptionRequested():
                    if shutting_down is None:
                        shutting_down = time.monotonic()
                        node.arm.stop()
                        node.release_agv()
                        node.navigation_ui.cancel()
                    if (not node.arm.busy and node.agv_pending is None and not node.navigation_ui.busy
                            or time.monotonic() - shutting_down > 3.0):
                        break
                executor.spin_once(timeout_sec=0.015)
                now = time.monotonic()
                with self.lock:
                    pulse = self.pulse
                if shutting_down is None:
                    self.handle_commands(node)
                    if now - last_camera_check >= .5:
                        node.check_camera_streams(now)
                        last_camera_check = now
                if node.arm.enabled and (now - pulse[0] > 0.4 or not node.arm_exclusive()
                                         or not node.arm.feedback.fresh(node.arm.now_ns())):
                    node.arm.stop()
                node.arm.poll()
                if shutting_down is None:
                    node.sync_arm_route()
                if now - last_frame >= 0.05:
                    node.poll_agv(now, pulse)
                    snapshot = node.snapshot(now)
                    with self.lock:
                        self.latest = snapshot
                    last_frame = now
        except Exception as error:
            with self.lock:
                self.latest = {'fatal': str(error)}
        finally:
            if node is not None:
                if rclpy.ok():
                    node.arm.stop()
                    node.release_agv()
                if executor is not None:
                    executor.shutdown()
                node.destroy_node()

    def handle_commands(self, node):
        while True:
            try:
                name, args = self.commands.get_nowait()
            except Empty:
                return
            try:
                node.command(name, args)
                if name != 'agv_enable':
                    node.errors.pop('操作', None)
            except Exception as error:
                node.errors['操作'] = str(error)
