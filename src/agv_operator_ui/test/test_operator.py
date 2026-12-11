import math
import os
import time
from pathlib import Path
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist, TwistStamped, Vector3
import numpy as np
from PyQt5.QtWidgets import QApplication
from PyQt5.QtCore import Qt
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Header
from std_srvs.srv import SetBool
import xacro

from agv_operator_ui.app import OperatorWindow, load_config
from agv_operator_ui.arm_targets import ArmTargets
from agv_operator_ui.images import decode_image
from agv_operator_ui.manual_agv import (
    GUARDED, HEARTBEAT, INPUT, LEASE_SECONDS, RAW, ManualAgvGate, valid_velocity,
)
from agv_operator_ui.model import RobotModel
from agv_operator_ui.processes import launch_command


@pytest.fixture
def ros(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '131')
    rclpy.init()
    yield
    rclpy.try_shutdown()


def config():
    return dict(load_config(None), use_sim_time=False)


@pytest.fixture(scope='module')
def qt():
    os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
    return QApplication.instance() or QApplication([])


def wait_until(predicate, step, seconds=5):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        step()
        if predicate():
            return True
        time.sleep(0.02)
    return False


def test_image_units_and_independent_start_commands():
    bridge = CvBridge()
    color = np.array([[[3, 2, 1]]], dtype=np.uint8)
    assert decode_image(bridge, bridge.cv2_to_imgmsg(color, 'bgr8'),
                        False, config())[0].tolist() == [[[1, 2, 3]]]
    for values, encoding in ((np.array([[0, 1230]], dtype=np.uint16), '16UC1'),
                             (np.array([[np.nan, 1.23]], dtype=np.float32), '32FC1')):
        rgb, measured = decode_image(bridge, bridge.cv2_to_imgmsg(values, encoding),
                                     True, config())
        assert measured[0, 1] == pytest.approx(1230)
        assert not rgb[0, 0].any()
    assert launch_command('相机', config())[2] == 'camera'
    assert launch_command('机械臂', dict(config(), arm_ip='192.0.2.3'))[3] == (
        'arm2_manual_hardware.launch.py')
    assert launch_command('AGV', dict(config(), agv_ip='192.0.2.4'))[3] == (
        'seer_odometry.launch.py')


def test_gate_deadman_and_unhealthy_graph(ros, monkeypatch):
    node = ManualAgvGate()
    sent = []
    node.raw = SimpleNamespace(publish=sent.append)
    node.guard = {'stopped_confirmed': 'true'}
    monkeypatch.setattr(node, 'graph_ok', lambda: True)
    monkeypatch.setattr(node, 'guard_ok', lambda: True)
    monkeypatch.setattr(node, 'count_publishers', lambda _: 1)
    try:
        assert node.enable(SetBool.Request(data=True), SetBool.Response()).success
        direction = Twist(linear=Vector3(x=0.05))
        stamp = node.get_clock().now().to_msg()
        node.drive(TwistStamped(header=Header(stamp=stamp), twist=direction))
        assert len(sent) == 1 and sent[0].linear.x == 0.05
        node.drive(TwistStamped(header=Header(stamp=stamp), twist=direction))
        assert len(sent) == 1  # Replayed command cannot extend the lease.
        node.last_command -= LEASE_SECONDS
        node.tick()
        assert not node.armed and sent[-1] == Twist()
        monkeypatch.setattr(node, 'graph_ok', lambda: False)
        assert not node.enable(SetBool.Request(data=True), SetBool.Response()).success
        assert not valid_velocity(Twist(linear=Vector3(x=0.1, y=0.1)))
        assert not valid_velocity(Twist(linear=Vector3(x=math.nan)))
    finally:
        node.destroy_node()


def test_gate_releases_on_navigation_discovery(ros):
    gate = ManualAgvGate()
    guard = rclpy.create_node('navigation_guard')
    collision = rclpy.create_node('operator_collision_monitor')
    odometry = rclpy.create_node('seer_odometry')
    lidar = rclpy.create_node('lidar_node')
    ui = rclpy.create_node('operator_ui_fixture')
    executor = SingleThreadedExecutor()
    nodes = [gate, guard, collision, odometry, lidar, ui]
    for node in nodes:
        executor.add_node(node)
    captured = []
    collision.create_subscription(Twist, RAW, captured.append, 1)
    collision.create_publisher(Twist, GUARDED, 1)
    guard.create_subscription(Twist, GUARDED, lambda _: None, 1)
    guard.create_subscription(Header, HEARTBEAT, lambda _: None, 1)
    diagnostics = guard.create_publisher(DiagnosticArray, '/diagnostics', 10)
    command = ui.create_publisher(TwistStamped, INPUT, 1)
    status = DiagnosticStatus(name='/navigation_guard', values=[
        KeyValue(key='controller_connected', value='true'),
        KeyValue(key='state', value='Ready'),
        KeyValue(key='stopped_confirmed', value='true'),
    ])

    def step(drive=False):
        header = Header(stamp=ui.get_clock().now().to_msg())
        diagnostics.publish(DiagnosticArray(header=header, status=[status]))
        if drive:
            command.publish(TwistStamped(header=header, twist=Twist(linear=Vector3(x=0.05))))
        for _ in range(4):
            executor.spin_once(timeout_sec=0.005)

    try:
        assert wait_until(lambda: gate.graph_ok() and gate.guard_ok(), step)
        assert gate.enable(SetBool.Request(data=True), SetBool.Response()).success
        assert wait_until(lambda: captured and captured[-1].linear.x == 0.05, lambda: step(True))
        navigation = rclpy.create_node('controller_server')
        nodes.append(navigation)
        assert wait_until(lambda: not gate.armed and captured[-1] == Twist(), lambda: step(True))
    finally:
        executor.shutdown()
        for node in nodes:
            node.destroy_node()


def test_window_two_live_streams_expire_independently(ros, qt):
    node = rclpy.create_node('operator_camera_fixture')
    color = node.create_publisher(Image,
                                  '/color/image_raw', 10)
    depth = node.create_publisher(Image,
                                  '/depth/image_raw', 10)
    joint = node.create_publisher(JointState, '/joint_states', 10)
    bridge = CvBridge()
    window = OperatorWindow(dict(config(), feedback_timeout=0.35), enable_rendering=False)
    window.show()

    def publish(include_depth=True):
        color.publish(bridge.cv2_to_imgmsg(np.ones((4, 5, 3), np.uint8), 'rgb8'))
        if include_depth:
            depth.publish(bridge.cv2_to_imgmsg(np.full((4, 5), 999, np.uint16), '16UC1'))
        joint.publish(JointState(header=Header(stamp=node.get_clock().now().to_msg()),
                                 name=['joint'], position=[0.]))
        qt.processEvents()

    def depth_reader_ids():
        return [tuple(info.endpoint_gid) for info in node.get_subscriptions_info_by_topic('/depth/image_raw')
                if info.node_name == 'agv_operator_ui']

    try:
        assert wait_until(lambda: window.badges['相机'].text().endswith('就绪'), publish)
        original = depth_reader_ids()
        assert len(original) == 1
        assert wait_until(lambda: window.badges['相机'].text().endswith('数据过期'),
                          lambda: publish(False))
        assert window.color_view.rgb is not None and window.depth_view.rgb is None
        assert wait_until(lambda: bool(depth_reader_ids()) and depth_reader_ids() != original,
                          lambda: publish(False))
        window.show_page('相机')
        assert window.pages.currentWidget() is window.page_by_title['相机']
        assert wait_until(lambda: window.depth_view.rgb is not None, publish)
    finally:
        window.close()
        assert wait_until(lambda: window.close_complete, qt.processEvents)
        node.destroy_node()


def test_window_launches_only_checked_devices_and_continues_on_failure(ros, qt, monkeypatch):
    window = OperatorWindow(config(), enable_rendering=False)
    window.show()
    launched = []
    monkeypatch.setattr(window.processes, 'start', lambda device, command: launched.append(device))
    window.show_page('连接与日志')
    try:
        assert wait_until(lambda: window.snap.get('ready') is not None, qt.processEvents)
        assert not window.start_selected.isEnabled()
        window.fields['arm_ip'].setText('192.0.2.3')
        window.device_selection['相机'].setChecked(True)
        window.device_selection['机械臂'].setChecked(True)
        window.start_selected.click()
        assert launched == ['相机', '机械臂']
        assert not window.processes.errors

        launched.clear()
        window.fields['arm_ip'].clear()
        window.fields['agv_ip'].setText('192.0.2.4')
        window.device_selection['相机'].setChecked(False)
        window.device_selection['AGV'].setChecked(True)
        window.start_selected.click()
        assert launched == ['AGV']
        assert '机械臂' in window.processes.errors

        launched.clear()
        window.fields['arm_ip'].setText('192.0.2.3')
        window.start_all.click()
        assert launched == ['相机', '机械臂', 'AGV']
    finally:
        window.close()
        assert wait_until(lambda: window.close_complete, qt.processEvents)


def test_planning_backend_launch_reuses_the_manual_driver(ros, qt, monkeypatch):
    window = OperatorWindow(config(), enable_rendering=False)
    launched = []
    monkeypatch.setattr(window.processes, 'start', lambda name, command: launched.append((name, command)))
    window.snap = {'task_graph': {'agv_hardware_topic_node', 'agv_operator_ui'}}
    try:
        window.scan_page.start.click()
        [(name, command)] = launched
        assert name == '路径规划'
        assert command[:4] == ['ros2', 'launch', 'pathplanner', 'ros2_pathplanner_launch.py']
        assert {'operator_mode:=true', 'operator_shared_arm:=true'}.issubset(command)
        assert 'enable_shared_scan:=true' in launch_command('机械臂', config())
    finally:
        window.close()
        assert wait_until(lambda: window.close_complete, qt.processEvents)


def test_network_fields_connect_devices_individually(ros, qt, monkeypatch):
    window = OperatorWindow(config(), enable_rendering=False)
    window.show_page('连接与日志')
    window.show()
    launched = []
    monkeypatch.setattr(window.processes, 'start', lambda device, command: launched.append((device, command)))
    try:
        assert wait_until(window.start_buttons['机械臂'].isEnabled, qt.processEvents)
        window.fields['arm_ip'].setText('192.168.300.2')
        window.start_buttons['机械臂'].click()
        assert not launched
        assert wait_until(lambda: '格式无效' in window.connection_states['机械臂'].text(), qt.processEvents)
        window.fields['arm_ip'].setText('192.0.2.3')
        window.fields['arm_ip'].returnPressed.emit()
        window.fields['agv_ip'].setText('192.0.2.4')
        window.start_buttons['AGV'].click()
        assert [device for device, _ in launched] == ['机械臂', 'AGV']
        assert 'robot_ip:=192.0.2.3' in launched[0][1]
        assert 'connection:=192.0.2.4' in launched[1][1]
    finally:
        window.close()
        assert wait_until(lambda: window.close_complete, qt.processEvents)


def test_arm_targets_convert_units_and_save_without_sending(qt, tmp_path, monkeypatch):
    from PyQt5.QtCore import QSettings
    from PyQt5.QtWidgets import QInputDialog
    import agv_operator_ui.arm_targets as targets

    filename = str(tmp_path / 'presets.ini')
    monkeypatch.setattr(targets, 'QSettings', lambda *args: QSettings(filename, QSettings.IniFormat))
    monkeypatch.setattr(QInputDialog, 'getText', lambda *args: ('工位 A', True))
    commands = []
    arm = {'target_ready': True, 'positions_deg': [10, 20, 30, 40, 50, 60],
           'sdk_pose_display': [100, 200, 300, 10, 20, 30]}
    joint = ArmTargets(False, lambda *args: commands.append(args))
    joint.update_arm(arm, False)
    joint.copy.click()
    joint.save.click()
    joint.move.click()
    assert not commands
    saved = ArmTargets(False, lambda *args: commands.append(args))
    saved.load_preset('工位 A')
    saved.update_arm(arm, True)
    saved.move.click()
    assert commands[-1][:2] == ('arm_target', False)
    assert commands[-1][2] == pytest.approx(np.deg2rad(arm['positions_deg']))
    saved.angle_unit.setCurrentIndex(1)
    assert saved.fields[0].accessibleName() == 'J1 (rad)'
    assert saved.values() == pytest.approx(np.deg2rad(arm['positions_deg']))
    saved.fields[0].setText('0.5')
    saved.move.click()
    assert commands[-1][2][0] == pytest.approx(0.5)
    saved.fields[0].setText('3.01')
    assert not saved.move.isEnabled()
    saved.load_preset('工位 A')
    assert saved.values() == pytest.approx(np.deg2rad(arm['positions_deg']))
    monkeypatch.setattr(QInputDialog, 'getText', lambda *args: ('弧度位姿', True))
    saved.fields[0].setText('0.5')
    saved.save.click()
    saved.angle_unit.setCurrentIndex(0)
    saved.load_preset('弧度位姿')
    assert saved.values()[0] == pytest.approx(math.degrees(0.5))
    tcp = ArmTargets(True, lambda *args: commands.append(args))
    tcp.update_arm(arm, True)
    tcp.copy.click()
    tcp.move.click()
    assert commands[-1][:2] == ('arm_target', True)
    assert commands[-1][2] == pytest.approx([.1, .2, .3, *np.deg2rad([10, 20, 30])])


def test_device_addresses_prefill_and_persist(ros, qt, tmp_path, monkeypatch):
    from PyQt5.QtCore import QSettings
    import agv_operator_ui.app as app_module

    class TemporarySettings(QSettings):
        def __init__(self, *args):
            super().__init__(str(tmp_path / 'operator.ini'), QSettings.IniFormat)

    monkeypatch.setattr(app_module, 'QSettings', TemporarySettings)
    window = OperatorWindow(config(), enable_rendering=False)
    try:
        assert window.fields['arm_ip'].text() == '192.168.1.158'
        assert window.fields['agv_ip'].text() == '192.168.1.109'
        window.fields['arm_ip'].setText('192.0.2.158')
        window.fields['agv_ip'].setText('192.0.2.109')
        window.save_connection_ips.click()
        assert '已保存' in window.default_ips_status.text()
        window.fields['agv_ip'].setText('192.0.2.300')
        window.save_connection_ips.click()
        assert '格式无效' in window.default_ips_status.text()
    finally:
        window.close()
        assert wait_until(lambda: window.close_complete, qt.processEvents)
    reopened = OperatorWindow(config(), enable_rendering=False)
    try:
        assert reopened.fields['arm_ip'].text() == '192.0.2.158'
        assert reopened.fields['agv_ip'].text() == '192.0.2.109'
        assert not reopened.fields['agv_ip'].isModified()
        assert not reopened.processes.running
    finally:
        reopened.close()
        assert wait_until(lambda: reopened.close_complete, qt.processEvents)


def test_global_logs_stay_visible_and_record_when_collapsed(ros, qt):
    window = OperatorWindow(config(), enable_rendering=False)
    window.show()
    try:
        qt.processEvents()
        window.processes.log.emit('规划节点启动')
        for index in range(window.nav.count()):
            window.nav.setCurrentRow(index)
            assert window.logs.isVisible()
            assert '规划节点启动' in window.logs.toPlainText()
        window.log_toggle.click()
        assert window.logs.isHidden()
        window.calibration.notify('标定结果已保存')
        window.log_toggle.click()
        for _ in range(2):
            window.log_status('导航', '已到达目标')
        text = window.logs.toPlainText()
        assert window.logs.isVisible()
        assert '[手眼标定] 标定结果已保存' in text
        assert text.count('[导航] 已到达目标') == 1
    finally:
        window.close()
        assert wait_until(lambda: window.close_complete, qt.processEvents)


def test_embedded_calibration_session_handoff_and_shutdown(ros, qt, tmp_path, monkeypatch):
    monkeypatch.setattr(QApplication, 'applicationState', lambda: Qt.ApplicationActive)
    observer = rclpy.create_node('calibration_handoff_test')
    window = OperatorWindow(config(), enable_rendering=False)
    window.show()
    page = window.calibration
    topic = '/arm2_manual/heartbeat'

    def publishers():
        return [info.node_name for info in observer.get_publishers_info_by_topic(topic)]

    try:
        window.show_page('机械臂')
        assert wait_until(lambda: publishers() == ['agv_operator_ui'], qt.processEvents)
        window.show_page('手眼标定')
        assert window.nav.currentItem().text() == '手眼标定'
        assert window.pages.currentWidget() is window.calibration_scroll
        assert window.calibration_scroll.widget() is page
        assert wait_until(lambda: page.motion_available and not publishers(), qt.processEvents)

        page.output.setText(str(tmp_path))
        page.start_button.click()
        assert wait_until(lambda: page._ready and publishers() == ['handeye_calibration_gui'],
                          qt.processEvents)
        directory = Path(page.snapshot_data['directory'])
        assert directory.parent == tmp_path and directory.is_dir()
        window.show_page('机械臂')
        assert not page.motion_available and not window.arm_route
        assert window.calibration_live()
        assert publishers() == ['handeye_calibration_gui']
        page.stop_session()
        assert wait_until(lambda: page.worker is None and publishers() == ['agv_operator_ui'],
                          qt.processEvents)

        window.show_page('手眼标定')
        page.start_button.click()
        assert wait_until(lambda: page._ready, qt.processEvents)
    finally:
        window.close()
        assert wait_until(lambda: window.close_complete, qt.processEvents)
        assert page.worker is None
        observer.destroy_node()


@pytest.mark.skipif(os.environ.get('AGV_UI_TEST_GL') != '1', reason='requires desktop OpenGL')
def test_real_urdf_mesh_updates(qt):
    robot = Path(get_package_share_directory('agv_description')) / 'urdf/agv_robot.urdf.xacro'
    description = xacro.process_file(str(robot)).toxml()
    model = RobotModel(True)
    model.show()
    qt.processEvents()
    try:
        identity = ((0., 0., 0.), (0., 0., 0., 1.))
        poses = {'base_link': identity}
        model.update_model(description, dict(frame='base_link', poses=poses, fresh=True))
        assert not model.error
        assert len(model.actors) >= 10
        name, _, actor, _ = next(entry for entry in model.actors if entry[0] == 'base_link')
        assert actor.GetVisibility()
        moved = dict(poses, **{name: ((0.1, 0., 0.), (0., 0., 0., 1.))})
        model.update_model(description, dict(frame='base_link', poses=moved, fresh=True))
        assert actor.GetUserMatrix().GetElement(0, 3) == pytest.approx(0.1)
    finally:
        model.finalize()
        model.close()
