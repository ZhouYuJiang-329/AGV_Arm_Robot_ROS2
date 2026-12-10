"""Dead-man input for the dedicated collision-monitor and chassis-guard chain."""
import math
import time
from xml.etree import ElementTree

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist, TwistStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import SetBool

PREFIX = '/operator_agv'
INPUT = PREFIX + '/drive'
RAW = PREFIX + '/manual_raw'
GUARDED = PREFIX + '/manual_guarded'
HEARTBEAT = PREFIX + '/heartbeat'
ARMED = PREFIX + '/armed'
ENABLE = PREFIX + '/enable'
LIMIT_LINEAR = 0.1
LIMIT_ANGULAR = 0.15
LEASE_SECONDS = 0.25

NAVIGATION_NODES = {
    'controller_server', 'velocity_smoother', 'collision_monitor', 'behavior_server',
    'bt_navigator', 'agv_navigation_execution_gate', 'navigation_execution_gate',
    'robot_move', 'robot_move_node', 'universal_robot_driver',
}


def valid_velocity(twist):
    values = (twist.linear.x, twist.linear.y, twist.linear.z,
              twist.angular.x, twist.angular.y, twist.angular.z)
    return (all(map(math.isfinite, values)) and values[2:5] == (0., 0., 0.)
            and math.hypot(*values[:2]) <= LIMIT_LINEAR
            and abs(values[-1]) <= LIMIT_ANGULAR)


class ManualAgvGate(Node):
    def __init__(self):
        super().__init__('operator_manual_agv_gate')
        self.linear_limit = self.declare_parameter('max_linear_speed', LIMIT_LINEAR).value
        self.angular_limit = self.declare_parameter('max_angular_speed', LIMIT_ANGULAR).value
        if not (0 < self.linear_limit <= LIMIT_LINEAR and 0 < self.angular_limit <= LIMIT_ANGULAR):
            raise ValueError('AGV 手动速度上限无效')
        self.raw = self.create_publisher(Twist, RAW, 1)
        self.heartbeat = self.create_publisher(Header, HEARTBEAT, 1)
        self.armed_pub = self.create_publisher(Bool, ARMED, 1)
        self.create_subscription(TwistStamped, INPUT, self.drive, 1)
        self.create_subscription(DiagnosticArray, '/diagnostics', self.diagnostics, 10)
        self.create_subscription(String, '/robot_description', self.description,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(SetBool, ENABLE, self.enable)
        self.create_timer(0.05, self.tick)
        self.armed = False
        self.driving = False
        self.armed_at = 0
        self.last_stamp = 0
        self.last_command = 0.0
        self.guard_at = 0.0
        self.guard = {}
        self.arm_only = False

    def description(self, message):
        try:
            hardware = ElementTree.fromstring(message.data).findall('ros2_control/hardware')
            self.arm_only = len(hardware) == 1 and all(
                hardware[0].findtext(f"param[@name='{field}']") == 'true'
                for field in ('external_navigation', 'manual_start_unpowered'))
        except ElementTree.ParseError:
            self.arm_only = False

    def graph_ok(self):
        names = self.get_node_names()
        if NAVIGATION_NODES.intersection(names):
            return False
        if 'controller_manager' in names and (names.count('controller_manager') != 1
                                             or self.count_publishers('/robot_description') != 1
                                             or not self.arm_only):
            return False
        if any(self.count_subscribers(topic) for topic in ('/cmd_vel', '/legacy_cmd_vel')):
            return False
        if any(names.count(name) != 1 for name in (
                'navigation_guard', 'operator_collision_monitor', 'operator_manual_agv_gate',
                'seer_odometry', 'lidar_node')):
            return False
        for topic, publisher, subscriber in (
                (RAW, 'operator_manual_agv_gate', 'operator_collision_monitor'),
                (GUARDED, 'operator_collision_monitor', 'navigation_guard'),
                (HEARTBEAT, 'operator_manual_agv_gate', 'navigation_guard')):
            if [info.node_name for info in self.get_publishers_info_by_topic(topic)] != [publisher]:
                return False
            if not any(info.node_name == subscriber
                       for info in self.get_subscriptions_info_by_topic(topic)):
                return False
        return True

    def guard_ok(self):
        return (time.monotonic() - self.guard_at < 0.4
                and self.guard.get('controller_connected') == 'true'
                and self.guard.get('state') in {'Ready', 'Active', 'CommandedStop'}
                and all(value == 'healthy' for key, value in self.guard.items()
                        if key.startswith('input:')))

    def diagnostics(self, message):
        stamp = message.header.stamp
        age = (self.get_clock().now().nanoseconds - (stamp.sec * 10**9 + stamp.nanosec)) / 1e9
        if not 0 <= age < 0.4:
            return
        for status in message.status:
            if status.name == '/navigation_guard':
                self.guard = {field.key: field.value for field in status.values}
                self.guard_at = time.monotonic()

    def enable(self, request, response):
        if not request.data:
            self.release()
            response.success, response.message = True, '已结束手动控制'
        elif (self.graph_ok() and self.guard_ok() and self.guard.get('stopped_confirmed') == 'true'
              and self.count_publishers(INPUT) == 1 and not self.armed):
            self.armed = True
            self.armed_at = self.get_clock().now().nanoseconds
            self.last_command = time.monotonic()
            response.success, response.message = True, '已获得 AGV 手动控制权'
        else:
            response.message = '手动链路未就绪、已有控制者或导航正在运行'
        return response

    def release(self):
        if self.driving:
            self.raw.publish(Twist())
        self.armed = self.driving = False

    def drive(self, message):
        if not self.armed:
            return
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if stamp <= max(self.armed_at, self.last_stamp) or not 0 <= age < LEASE_SECONDS:
            return
        if not valid_velocity(message.twist) or not self.graph_ok() or not self.guard_ok():
            self.release()
            return
        self.last_stamp = stamp
        self.last_command = time.monotonic()
        twist = message.twist
        magnitude = math.hypot(twist.linear.x, twist.linear.y)
        if magnitude > self.linear_limit:
            twist.linear.x *= self.linear_limit / magnitude
            twist.linear.y *= self.linear_limit / magnitude
        twist.angular.z = max(-self.angular_limit, min(self.angular_limit, twist.angular.z))
        moving = bool(twist.linear.x or twist.linear.y or twist.angular.z)
        if moving or self.driving:
            self.raw.publish(twist)
        self.driving = moving

    def tick(self):
        healthy_graph = self.graph_ok()
        if healthy_graph:
            self.heartbeat.publish(Header(
                stamp=self.get_clock().now().to_msg(), frame_id='navigation_execution_gate'))
        if self.armed and (not healthy_graph or not self.guard_ok()
                           or self.count_publishers(INPUT) != 1
                           or time.monotonic() - self.last_command >= LEASE_SECONDS):
            self.release()
        self.armed_pub.publish(Bool(data=self.armed))


def main():
    rclpy.init()
    node = ManualAgvGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.release()
        node.destroy_node()
        rclpy.try_shutdown()
