"""Manual-control acknowledgement races and physical-feedback gating."""

import math
import time

import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

from handeye_calibration.arm_control import JOINTS, JointFeedback
from handeye_calibration.node import HandeyeNode


def joint_message(stamp_ns, positions=None):
    msg = JointState()
    msg.header.stamp = Time(nanoseconds=stamp_ns).to_msg()
    msg.name = JOINTS
    msg.position = positions if positions is not None else [0.0]*6
    return msg


def test_feedback_requires_continuous_stability_and_fresh_timestamps():
    feedback = JointFeedback()
    start = 10_000_000_000
    for index in range(7):
        stamp = start + index*100_000_000
        feedback.update(joint_message(stamp), stamp, now=100+index*0.1)
    assert feedback.settled_stamp_ns is not None
    assert feedback.fresh(stamp, now=100.6)
    assert not feedback.fresh(stamp+600_000_000, now=101.2)
    positions = [math.radians(1), 0.0, 0.0, 0.0, 0.0, 0.0]
    feedback.update(joint_message(stamp+100_000_000, positions), stamp+100_000_000, now=100.7)
    assert feedback.settled_stamp_ns is None
    for index in range(8, 15):
        t = start + index*100_000_000
        feedback.update(joint_message(t, positions), t, now=100+index*0.1)
    assert feedback.settled_stamp_ns is not None
    feedback.update(joint_message(t-100_000_000), t, now=101.5)
    assert feedback.settled_stamp_ns is None  # old/out-of-order state cannot arm capture


class PendingClient:
    def __init__(self):
        self.requests = []
    def service_is_ready(self):
        return True
    def call_async(self, request):
        future = Future()
        self.requests.append((request, future))
        return future


def test_stop_cancels_a_late_enable_acknowledgement(tmp_path):
    rclpy.init()
    node = HandeyeNode([Parameter('output_directory', value=str(tmp_path))])
    try:
        arm = node.arm
        client = PendingClient()
        arm.enable_client = client
        arm.jog_client = PendingClient()
        arm.feedback.positions = np.zeros(6)
        arm.feedback.stamp_ns = arm.now_ns()
        arm.feedback.received_at = time.monotonic()
        arm.feedback.settled_stamp_ns = arm.feedback.stamp_ns
        arm.set_enabled(True)
        arm.stop()
        assert [r.data for r, _ in client.requests] == [True, False]
        client.requests[1][1].set_result(SetBool.Response(success=True))
        arm.poll()
        client.requests[0][1].set_result(SetBool.Response(success=True))
        arm.poll()
        assert [r.data for r, _ in client.requests] == [True, False, False]
        assert not arm.enabled and arm.stopping
        assert not arm.jog_client.requests
        with pytest.raises(ValueError):
            arm.jog(0, math.radians(1), 0.05)
        client.requests[2][1].set_result(SetBool.Response(success=True))
        arm.poll()
        assert not arm.owned
        with pytest.raises(ValueError):
            arm.assert_capture_ready(arm.now_ns())
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_cartesian_fresh_pose_limits_and_late_ack_stop(tmp_path):
    from geometry_msgs.msg import PoseStamped
    from arm_manual_interfaces.srv import JogCartesian

    rclpy.init()
    node = HandeyeNode([Parameter('output_directory', value=str(tmp_path))])
    try:
        arm = node.arm
        arm.enable_client = PendingClient()
        arm.cartesian_client = PendingClient()
        arm.enabled = arm.owned = True
        arm.feedback.positions = np.zeros(6)
        arm.feedback.stamp_ns = arm.now_ns()
        arm.feedback.received_at = time.monotonic()
        arm.feedback.settled_stamp_ns = arm.feedback.stamp_ns
        args = dict(axis=3, frame=1, delta=math.radians(0.1),
                    linear_speed=0.001, angular_speed=math.radians(0.5))
        with pytest.raises(ValueError):
            arm.jog_cartesian(**args)  # valid TF/joints cannot replace SDK TCP feedback
        pose = PoseStamped()
        pose.header.stamp = node.get_clock().now().to_msg()
        pose.header.frame_id = 'sdk_reference'
        pose.pose.orientation.w = 1.0
        arm.receive_pose(pose)
        for invalid in [dict(frame=2), dict(delta=float('nan')), dict(delta=math.radians(3)),
                        dict(angular_speed=math.radians(200)), dict(linear_speed=0.301)]:
            with pytest.raises(ValueError):
                arm.jog_cartesian(**(args | invalid))
        arm._pose_at -= 1
        with pytest.raises(ValueError):
            arm.jog_cartesian(**args)
        arm._pose_at = time.monotonic()
        arm.jog_cartesian(**args)
        assert arm.busy and len(arm.cartesian_client.requests) == 1
        with pytest.raises(ValueError):
            arm.jog(0, math.radians(1), 0.01)
        arm.stop()
        arm.enable_client.requests[0][1].set_result(SetBool.Response(success=True))
        arm.poll()
        arm.cartesian_client.requests[0][1].set_result(JogCartesian.Response(
            success=True, target_pose=[0., 0., 0., 0.001, 0., 0.]))
        arm.poll()
        assert not arm.enabled and arm.cartesian_target is None
        assert len(arm.enable_client.requests) == 2  # stop repeated after late accept
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_cartesian_rejection_survives_stop_and_release(tmp_path):
    from arm_manual_interfaces.srv import JogCartesian
    rclpy.init()
    node = HandeyeNode([Parameter('output_directory', value=str(tmp_path))])
    try:
        arm = node.arm
        arm.enable_client = PendingClient()
        arm.enabled = arm.owned = True
        rejected = Future()
        arm.pending['cartesian'] = (rejected, time.monotonic())
        rejected.set_result(JogCartesian.Response(success=False, message='SDK逆解失败：test reason'))
        arm.poll()
        arm.enable_client.requests[0][1].set_result(SetBool.Response(success=True))
        arm.poll()
        assert 'SDK逆解失败：test reason' in arm.snapshot()['message']
        assert arm.snapshot()['last_error'] == 'SDK逆解失败：test reason'
        assert node.stream_status()['arm']['last_error'] == 'SDK逆解失败：test reason'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_status_does_not_keep_old_stopped_message_when_feedback_moves(tmp_path):
    from collections import deque
    rclpy.init()
    node = HandeyeNode([Parameter('output_directory', value=str(tmp_path))])
    try:
        arm = node.arm
        arm.phase = '已确认停稳，手动控制已释放'
        stamp = arm.now_ns()
        moved = np.zeros(6)
        moved[5] = math.radians(0.13)
        arm.feedback.positions = moved
        arm.feedback.stamp_ns = stamp
        arm.feedback.received_at = time.monotonic()
        arm.feedback.history = deque([(stamp-500_000_000, np.zeros(6)), (stamp, moved)])
        arm.feedback.settled_stamp_ns = None
        state = arm.snapshot()
        assert not state['stationary']
        assert '已确认停稳' not in state['message']
        assert 'J6' in state['message'] and '变化' in state['message']
        arm.feedback.received_at -= 1
        assert '过期' in arm.snapshot()['message']
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_no_command_but_joint_drift_triggers_stop_instead_of_unlocking(tmp_path):
    from collections import deque
    rclpy.init()
    node = HandeyeNode([Parameter('output_directory', value=str(tmp_path))])
    try:
        arm = node.arm
        arm.enable_client = PendingClient()
        arm.jog_client = PendingClient()
        arm.cartesian_client = PendingClient()
        arm.enabled = arm.owned = True
        stamp = arm.now_ns()
        moved = np.zeros(6)
        moved[5] = math.radians(0.13)
        arm.feedback.positions = moved
        arm.feedback.stamp_ns = stamp
        arm.feedback.received_at = time.monotonic()
        arm.feedback.history = deque([(stamp-500_000_000, np.zeros(6)), (stamp, moved)])
        arm.feedback.settled_stamp_ns = None
        arm._unexpected_motion_at = time.monotonic()-1.1
        arm.poll()
        assert not arm.enabled and arm.stopping
        assert len(arm.enable_client.requests) == 1 and not arm.enable_client.requests[0][0].data
        assert 'J6' in arm.last_error
        assert not arm.jog_client.requests and not arm.cartesian_client.requests
        with pytest.raises(ValueError):
            arm.assert_capture_ready(stamp)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_slow_idle_drift_is_caught_even_when_short_window_looks_stable(tmp_path):
    rclpy.init()
    node = HandeyeNode([Parameter('output_directory', value=str(tmp_path))])
    try:
        arm = node.arm
        arm.enable_client = PendingClient()
        arm.enabled = arm.owned = True
        arm.feedback.positions = np.zeros(6)
        arm.feedback.stamp_ns = arm.now_ns()
        arm.feedback.received_at = time.monotonic()
        arm.feedback.settled_stamp_ns = arm.feedback.stamp_ns
        arm.poll()  # Remember the actual position at the start of idle hold.
        for angle in [0.003, -0.003, 0.005]:
            arm.feedback.positions[5] = math.radians(angle)
            arm.poll()
            assert arm.enabled and not arm.enable_client.requests
        # Slowly accumulated movement can pass a 0.5s spread check.
        arm.feedback.positions[5] = math.radians(0.06)
        arm.poll()
        assert not arm.enabled and arm.stopping
        assert 'J6' in arm.last_error
        assert len(arm.enable_client.requests) == 1
        assert arm.enable_client.requests[0][0].data is False
    finally:
        node.destroy_node()
        rclpy.shutdown()
