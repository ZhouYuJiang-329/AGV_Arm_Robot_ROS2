import json
from threading import Thread
import time

from arm_manual_interfaces.msg import CheckedPath
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseArray
import numpy as np
from pathplanner_ros.batch_execution import SHARED_PATH_TOPIC
from pathplanner_ros.operator_batch import DRIVER_STATUS
from pathplanner_ros.pathplanner_ros2_node import PathPlannerROS2Node
import pytest
from PyQt5.QtCore import QPoint, Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication, QMessageBox
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Int32, String

from agv_operator_ui.app import OperatorWindow, load_config
from agv_operator_ui.scan_planning import ScanPlanningPage


class FakePlanner:
    def set_depth(self, depth):
        self.depth = depth
        self.mask_quality_report = {}
        self.calls = []

    def perform_segmentation(self, points, labels):
        self.calls.append((points, labels))
        x, y = map(int, points[0])
        mask = np.zeros(self.depth.shape, np.uint8)
        mask[y-4:y+5, x-4:x+5] = 1
        return mask

    def plan_selected_mask(self, mask, **_):
        rows, columns = np.nonzero(mask)
        self.scan_points = [(columns[0], rows[0]), (columns[-1], rows[-1])]

    def local_frames_to_scan_points(self):
        return [[10.0, 20.0, 900.0, 0., 0., 0.], [11.0, 21.0, 900.0, 0., 0., 0.]]


def wait_until(predicate, step, seconds=6):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        step()
        if predicate():
            return
        time.sleep(.02)
    assert predicate()


def test_repair_requires_explicit_execution_confirmation(monkeypatch):
    qt = QApplication.instance() or QApplication([])
    commands = []
    page = ScanPlanningPage(lambda *args: commands.append(args), lambda: None, lambda: None)
    page.show()
    try:
        state = {'ready': True, 'state': 'planned', 'repairable': True}
        page.refresh(state, None)
        assert page.repair.isVisible() and not page.execute.isEnabled()
        page.repair.click()
        assert commands == [('scan_command', 'repair')]

        skipped = [{'object_id': 3, 'first_point': 92, 'last_point': 96}]
        page.refresh(dict(state, repairable=False, executable=True, skipped_regions=skipped), None)
        dialogs = []
        monkeypatch.setattr(QMessageBox, 'question', lambda *args: dialogs.append(args[2]) or QMessageBox.No)
        page.execute.click()
        assert len(commands) == 1
        assert '92–96' in dialogs[0] and '漏扫' in dialogs[0]
        monkeypatch.setattr(QMessageBox, 'question', lambda *args: QMessageBox.Yes)
        page.execute.click()
        assert commands[-1] == ('scan_command', 'execute')
    finally:
        page.close()
        qt.processEvents()


@pytest.mark.parametrize('shared', [False, True])
def test_ui_selects_and_plans_multiple_frozen_objects(monkeypatch, tmp_path, shared):
    monkeypatch.setenv('ROS_DOMAIN_ID', '148')
    rclpy.init(args=['--ros-args', '-p', 'operator_mode:=true',
                    '-p', f'operator_shared_arm:={str(shared).lower()}',
                    '-p', f'operator_record_directory:={tmp_path}'])
    qt = QApplication.instance() or QApplication([])
    node = PathPlannerROS2Node()
    camera = rclpy.create_node('scan_camera_fixture')
    color = camera.create_publisher(Image, '/color/image_raw', 10)
    depth = camera.create_publisher(Image, '/depth/image_raw', 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = Thread(target=executor.spin, daemon=True)
    thread.start()
    fake = FakePlanner()
    node.planner = fake
    monkeypatch.setattr(node, 'configure_planner', lambda: None)
    bridge = CvBridge()
    window = OperatorWindow(dict(load_config(None), use_sim_time=False), enable_rendering=False)
    window.show()
    page = window.scan_page
    window.show_page('路径规划')

    def frame():
        rgb = bridge.cv2_to_imgmsg(np.full((60, 90, 3), 140, np.uint8), 'rgb8')
        depth_msg = bridge.cv2_to_imgmsg(np.full((60, 90), 900, np.uint16), '16UC1')
        rgb.header.stamp = depth_msg.header.stamp = camera.get_clock().now().to_msg()
        color.publish(rgb)
        depth.publish(depth_msg)
        qt.processEvents()

    def click(x, y):
        left, top, width, height = page.image.image_bounds()
        QTest.mouseClick(page.image, Qt.LeftButton,
                         pos=QPoint(left + int((x+.5)*width/90), top + int((y+.5)*height/60)))

    try:
        wait_until(lambda: page.freeze.isEnabled() and node.latest_batch_frame() is not None, frame)
        assert window.nav.currentItem().text() == '路径规划'
        assert not node.interactive_mode
        page.freeze.click()
        wait_until(lambda: page.image.selectable, frame)
        click(20, 20)
        click(65, 40)
        assert page.objects == [[(20, 20, 1)], [(65, 40, 1)]]
        page.plan.click()
        wait_until(lambda: page.state.get('state') == 'planned', frame)
        assert fake.calls == [([[20., 20.]], [1]), ([[65., 40.]], [1])]
        assert [result['count'] for result in page.state['objects']] == [2, 2]
        record = next(tmp_path.glob('scan-*/scan.json')).parent
        assert np.load(record / 'depth_mm.npy').shape == (60, 90)
        assert (record / 'rgb.png').is_file()
        assert len(list(record.glob('plan-*/mask-*.png'))) == 2
        assert not page.execute.isEnabled()
        if shared:
            assert '连接支持扫描的机械臂' in page.info.text()
        assert not page.dirty
        page.selected_object.setCurrentIndex(0)
        page.point_mode.setCurrentIndex(1)
        click(21, 21)
        page.point_mode.setCurrentIndex(2)
        click(30, 20)
        assert page.dirty and '重新分割' in page.info.text()
        assert not page.execute.isEnabled()
        page.plan.click()
        wait_until(lambda: page.state.get('state') == 'planned' and not page.dirty, frame)
        assert fake.calls == [([[20., 20.], [21., 21.], [30., 20.]], [1, 1, 0]), ([[65., 40.]], [1])]
        saved_plan = json.loads((record / 'plan-002' / 'objects.json').read_text())
        assert saved_plan['objects'][0]['prompts'] == {
            'points_px': [[20., 20.], [21., 21.], [30., 20.]], 'labels': [1, 1, 0]}
        assert node.count_publishers('/path_planner/cartesian_path') == 0
        page.clear.click()
        wait_until(lambda: not page.objects and 'image' not in page.state, frame)
    finally:
        window.close()
        wait_until(lambda: window.close_complete, qt.processEvents)
        executor.shutdown()
        thread.join(timeout=5)
        node.destroy_node()
        camera.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize('shared', [False, True])
def test_execute_requires_confirmation_and_reports_driver_result(monkeypatch, shared):
    monkeypatch.setenv('ROS_DOMAIN_ID', '149')
    execution_parameter = 'operator_shared_arm' if shared else 'batch_execute'
    rclpy.init(args=['--ros-args', '-p', 'operator_mode:=true', '-p', execution_parameter + ':=true'])
    qt = QApplication.instance() or QApplication([])
    node = PathPlannerROS2Node()
    driver = rclpy.create_node('agv_hardware_topic_node')
    driver_status = driver.create_publisher(String, DRIVER_STATUS, 10)
    power = driver.create_publisher(Int32, '/arm2_manual/power_state', 1)
    feedback = driver.create_publisher(JointState, '/arm2_manual/joint_states', 1)
    motions = []
    from geometry_msgs.msg import Pose
    from pathplanner.movl_check import BASE_LINK, JOINT_NAMES

    def move(message):
        motions.append(message)
        route = message.trajectory if shared else message
        stamp = route.header.stamp
        driver_status.publish(String(data=f'{stamp.sec}:{stamp.nanosec}|executing|执行中'))
        driver_status.publish(String(data=f'{stamp.sec}:{stamp.nanosec}|completed|完成 1 点'))

    if shared:
        driver.create_subscription(CheckedPath, SHARED_PATH_TOPIC, move, 1)
    else:
        driver.create_subscription(PoseArray, '/path_planner/cartesian_path', move, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(driver)
    thread = Thread(target=executor.spin, daemon=True)
    thread.start()
    window = OperatorWindow(dict(load_config(None), use_sim_time=False), enable_rendering=False)
    window.show()
    window.show_page('路径规划')
    page = window.scan_page

    def frame():
        power.publish(Int32(data=0))
        joints = JointState(name=list(JOINT_NAMES), position=[0.] * 6)
        joints.header.stamp = driver.get_clock().now().to_msg()
        feedback.publish(joints)
        qt.processEvents()

    try:
        wait_until(page.freeze.isEnabled, frame)
        # Stage a checked route through the real ROS bridge. The separate preview test
        # covers batch planning and the planner suites cover the MoveL checks.
        page.freeze.click()
        wait_until(lambda: page.state.get('owner') is not None, frame)
        owner = page.state['owner']
        node.operator_batch.owner = owner
        node.operator_batch.frame = ('fixture',)
        route = PoseArray(poses=[Pose()])
        route.header.frame_id = BASE_LINK
        node.operator_batch.prepared = (np.zeros(6), route)
        node.operator_batch.publish(owner, 'planned', '整批路线已通过检查', executable=True)
        wait_until(page.execute.isEnabled, frame)
        monkeypatch.setattr(QMessageBox, 'question', lambda *args: QMessageBox.No)
        page.execute.click()
        assert not motions
        monkeypatch.setattr(QMessageBox, 'question', lambda *args: QMessageBox.Yes)
        page.execute.click()
        wait_until(lambda: page.state.get('state') == 'completed', frame)
        assert len(motions) == 1
        if shared:
            assert list(motions[0].start_joints_rad) == [0.] * 6
            assert motions[0].trajectory.header.frame_id == BASE_LINK
        assert '完成 1 点' in page.info.text()
        assert not page.execute.isEnabled()
    finally:
        window.close()
        wait_until(lambda: window.close_complete, qt.processEvents)
        executor.shutdown()
        thread.join(timeout=5)
        node.destroy_node()
        driver.destroy_node()
        rclpy.try_shutdown()
