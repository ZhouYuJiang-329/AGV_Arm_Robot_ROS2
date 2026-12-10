import math
import os
from threading import Event, Thread
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path
from PyQt5.QtCore import Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster

from agv_operator_ui.app import OperatorWindow, load_config
from agv_operator_ui.navigation import MapGrid


def test_rotated_map_world_conversion_and_obstacles():
    grid = MapGrid(3, 2, 0.5, (5., -4., math.pi/2), bytes([0, 100, 255, 0, 0, 0]))
    x, y = grid.to_world(.5, 1.5)
    assert (x, y) == pytest.approx((4.75, -3.75))
    assert grid.to_image(x, y) == pytest.approx((.5, 1.5))
    assert grid.free_at(x, y)
    for point in ((1.5, 1.5), (2.5, 1.5), (-.5, .5), (3.5, .5)):
        assert not grid.free_at(*grid.to_world(*point))


def test_navigation_map_click_preview_execute_cancel_and_arrival(monkeypatch):
    os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('ROS_DOMAIN_ID', '146')
    app = QApplication.instance() or QApplication([])
    rclpy.init()
    node = rclpy.create_node('bt_navigator')
    guard = rclpy.create_node('navigation_guard')
    gate = rclpy.create_node('agv_navigation_execution_gate')
    executor = MultiThreadedExecutor(num_threads=3)
    for member in (node, guard, gate):
        executor.add_node(member)
    group = ReentrantCallbackGroup()
    preview_goals, nav_goals = [], []
    arrive = Event()
    fail = Event()
    exiting = Event()

    def preview(handle):
        request = handle.request
        preview_goals.append(request)
        path = Path(header=request.goal.header, poses=[request.start, request.goal])
        handle.succeed()
        return ComputePathToPose.Result(path=path)

    def navigate(handle):
        nav_goals.append(handle.request)
        handle.publish_feedback(NavigateToPose.Feedback(distance_remaining=1.5))
        until = time.monotonic() + 10
        while not exiting.is_set() and time.monotonic() < until:
            if fail.is_set():
                handle.abort()
                return NavigateToPose.Result(error_code=1, error_msg='测试目标不可达')
            if handle.is_cancel_requested:
                handle.canceled()
                return NavigateToPose.Result()
            if arrive.wait(.025):
                handle.succeed()
                return NavigateToPose.Result()
        handle.abort()
        return NavigateToPose.Result(error_msg='test goal expired')

    motion_server = ActionServer(node, NavigateToPose, '/navigate_to_pose', navigate,
                                 callback_group=group, cancel_callback=lambda _: CancelResponse.ACCEPT)
    planning_server = ActionServer(node, ComputePathToPose, '/compute_path_to_pose', preview,
                                   callback_group=group)
    def lifecycle(_, response):
        response.current_state.id = State.PRIMARY_STATE_ACTIVE
        return response

    node.create_service(GetState, '/bt_navigator/get_state', lifecycle, callback_group=group)
    maps = node.create_publisher(OccupancyGrid, '/map',
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    transforms = TransformBroadcaster(node)
    heartbeat = gate.create_publisher(Header, '/navigation/execution_heartbeat', 1)
    diagnostics = guard.create_publisher(DiagnosticArray, '/diagnostics', 1)
    grid = OccupancyGrid(header=Header(frame_id='map'))
    grid.info.width, grid.info.height, grid.info.resolution = 30, 30, .2
    grid.info.origin.orientation.w = 1.
    grid.data = [0] * 900
    grid.data[0] = 100
    maps.publish(grid)
    executor_thread = Thread(target=executor.spin, daemon=True)
    executor_thread.start()
    window = OperatorWindow(dict(load_config(None), use_sim_time=False), enable_rendering=False)
    window.show()
    window.show_page('导航')
    page = window.navigation_page
    ready = False
    status = DiagnosticStatus(name='/navigation_guard', values=[
        KeyValue(key='controller_connected', value='true'),
        KeyValue(key='motion_enabled', value='true'),
        KeyValue(key='state', value='Ready'),
    ])

    def wait_until(predicate):
        until = time.monotonic() + 5
        while time.monotonic() < until:
            stamp = node.get_clock().now().to_msg()
            tf = TransformStamped(header=Header(frame_id='map', stamp=stamp), child_frame_id='base_link')
            tf.transform.translation.x = 1.
            tf.transform.translation.y = 1.
            tf.transform.rotation.w = 1.
            transforms.sendTransform(tf)
            if ready:
                heartbeat.publish(Header(stamp=stamp, frame_id='navigation_execution_gate'))
                diagnostics.publish(DiagnosticArray(header=Header(stamp=stamp), status=[status]))
            app.processEvents()
            if predicate():
                return
            time.sleep(.02)
        pytest.fail(f'Navigation condition not reached: {page.mode.text()} / {page.status.text()}')

    def click(x, y):
        QTest.mouseClick(page.map, Qt.LeftButton, pos=page.map.to_screen(x, y).toPoint())

    try:
        wait_until(lambda: page.map.selectable)
        assert window.nav.currentItem().text() == '导航'
        assert not page.arm.isEnabled()
        click(.1, .1)
        wait_until(lambda: '空闲区域' in page.status.text())
        assert not preview_goals and not nav_goals
        click(2., 3.)
        wait_until(lambda: page.status.text() == '预览路径已生成')
        assert len(preview_goals) == 1 and not nav_goals
        assert preview_goals[0].goal.pose.position.x == pytest.approx(2., abs=.02)
        assert preview_goals[0].goal.pose.position.y == pytest.approx(3., abs=.02)
        assert page.map.path
        ready = True
        wait_until(page.arm.isEnabled)
        page.arm.click()
        wait_until(lambda: page.state.get('execute') and page.map.selectable)
        click(4., 2.)
        wait_until(lambda: len(nav_goals) == 1 and '1.50 m' in page.status.text())
        assert nav_goals[0].pose.header.frame_id == 'map'
        assert nav_goals[0].pose.pose.orientation.w == pytest.approx(1.)
        click(5., 1.)
        assert len(nav_goals) == 1
        page.cancel.click()
        wait_until(lambda: page.status.text() == '任务已取消')
        click(5., 1.)
        wait_until(lambda: len(nav_goals) == 2)
        arrive.set()
        wait_until(lambda: page.status.text() == '已到达目标')
        assert not window.snap.get('task_stopped')
        status.values = [
            KeyValue(key='controller_connected', value='true'),
            KeyValue(key='motion_enabled', value='true'),
            KeyValue(key='state', value='CommandedStop'),
            KeyValue(key='stopped_confirmed', value='true'),
            KeyValue(key='zero_ack', value='false'),
        ]
        status.message = '等待零速确认'
        wait_until(lambda: window.snap.get('guard_state') == status.message)
        assert not window.snap.get('task_stopped')
        status.values = [*status.values[:-1], KeyValue(key='zero_ack', value='true')]
        wait_until(lambda: window.snap.get('task_stopped'))
        arrive.clear()
        fail.set()
        start = page.map.to_screen(3., 3.).toPoint()
        end = page.map.to_screen(3., 4.).toPoint()
        QTest.mousePress(page.map, Qt.LeftButton, pos=start)
        QTest.mouseRelease(page.map, Qt.LeftButton, pos=end)
        wait_until(lambda: '测试目标不可达' in page.status.text())
        assert nav_goals[2].pose.pose.orientation.z == pytest.approx(math.sqrt(.5), abs=.02)
        ready = False
        wait_until(lambda: not page.state.get('execute'))
    finally:
        window.close()
        wait_until(lambda: window.close_complete)
        exiting.set()
        executor.shutdown(timeout_sec=5.)
        executor_thread.join(5.)
        motion_server.destroy()
        planning_server.destroy()
        for member in (node, guard, gate):
            member.destroy_node()
        rclpy.try_shutdown()
