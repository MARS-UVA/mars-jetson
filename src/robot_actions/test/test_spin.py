"""Tests for signed odometry turns and terminal stop commands."""

import math
from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import TransformStamped, Twist
import pytest
from rclpy.action import GoalResponse
from robot_action_interfaces.action import Spin
from tf2_ros import LookupException

from robot_actions.spin import SpinServer


@pytest.fixture
def server(monkeypatch):
    monkeypatch.setattr('robot_actions.spin.time.monotonic', lambda: 20.0)
    node = SimpleNamespace(
        goal=Mock(is_cancel_requested=False, request=Spin.Goal(angle=math.pi / 2)),
        velocity=Mock(), result=Mock(), get_logger=Mock(), odom_received=20.0,
        yaw=0.0, odom_frame='odom', previous_yaw=0.0, turned_angle=0.0, started=19.0,
        target_angle=None, progress_error=math.pi / 2, progress_time=19.0,
        tf_buffer=Mock(), busy=False, turn_speed=0.4,
        get_parameter=Mock(return_value=SimpleNamespace(value=0.4)),
    )
    node.command_turn = lambda error: SpinServer.command_turn(node, error)
    node.finish = lambda outcome: SpinServer.finish(node, outcome)
    node.absolute_yaw_in_odometry = lambda request: SpinServer.absolute_yaw_in_odometry(node, request)
    return node


@pytest.mark.parametrize('direction', [1, -1])
def test_turn_crosses_yaw_wrap_and_reports_signed_turn(server, direction):
    server.goal.request.angle *= direction
    server.get_parameter.return_value.value = 0.3
    assert SpinServer.on_goal(server, server.goal.request) == GoalResponse.ACCEPT
    server.get_parameter.assert_called_once_with('speed')
    server.previous_yaw = math.radians(170 * direction)
    server.yaw = math.radians(-170 * direction)
    SpinServer.tick(server)
    assert server.turned_angle == pytest.approx(math.radians(20 * direction))
    command = server.velocity.publish.call_args.args[0]
    assert command.linear.x == 0.0
    assert command.angular.z == 0.3 * direction

    # Keep the accepted speed near the target, even after a parameter change.
    server.get_parameter.return_value.value = 0.5
    server.yaw = math.radians(-101 * direction)
    SpinServer.tick(server)
    assert server.velocity.publish.call_args.args[0].angular.z == 0.3 * direction

    # Crossing the target stops the turn without a corrective reversal.
    server.yaw = math.radians(-98 * direction)
    SpinServer.tick(server)
    result = server.result.set_result.call_args.args[0]
    assert result.success
    assert result.turned_angle == pytest.approx(math.radians(92 * direction))
    server.velocity.publish.assert_called_with(Twist())


def test_slow_progress_near_goal_is_not_a_stall(server):
    server.target_angle = math.pi / 2
    server.turned_angle = math.radians(84.0)
    server.progress_error = math.radians(9.0)
    server.progress_time = 17.0
    SpinServer.tick(server)
    assert server.goal is not None
    assert server.progress_time == 20.0
    assert server.velocity.publish.call_args.args[0].angular.z > 0.0


@pytest.mark.parametrize('speed', [0.0, -0.1, math.inf, math.nan])
def test_invalid_spin_speed_is_rejected(server, speed):
    server.get_parameter.return_value.value = speed
    assert SpinServer.on_goal(server, Spin.Goal()) == GoalResponse.REJECT


def test_absolute_goal_uses_shortest_turn_across_yaw_wrap(server):
    server.yaw = math.radians(170)
    server.goal.request = Spin.Goal(index=Spin.Goal.ABSOLUTE, angle=math.radians(-170))
    SpinServer.tick(server)
    assert server.target_angle == pytest.approx(math.radians(20))
    assert server.velocity.publish.call_args.args[0].angular.z == 0.4
    server.yaw = math.radians(-169)
    SpinServer.tick(server)
    assert server.result.set_result.call_args.args[0].success


def test_absolute_goal_in_map_is_transformed_to_odometry(server):
    server.goal.request = Spin.Goal(index=Spin.Goal.ABSOLUTE, angle=0.0, frame_id='map')
    transform = TransformStamped()
    transform.transform.rotation.z = math.sin(math.pi / 12)
    transform.transform.rotation.w = math.cos(math.pi / 12)
    server.tf_buffer.lookup_transform.return_value = transform

    SpinServer.tick(server)

    assert server.target_angle == pytest.approx(math.pi / 6)
    assert server.tf_buffer.lookup_transform.call_args.args[:2] == ('odom', 'map')


def test_missing_absolute_goal_frame_stops_without_turning(server):
    server.goal.request = Spin.Goal(index=Spin.Goal.ABSOLUTE, angle=0.0, frame_id='map')
    server.tf_buffer.lookup_transform.side_effect = LookupException('No map transform')

    SpinServer.tick(server)

    server.velocity.publish.assert_called_once_with(Twist())
    assert server.result.set_result.call_args.args[0].outcome == 'FRAME_UNAVAILABLE'


@pytest.mark.parametrize('change, expected, status', [
    ({'odom_received': 19.0}, 'ODOMETRY_LOST', 'abort'),
    ({'started': 4.0}, 'TIMED_OUT', 'abort'),
    ({'progress_time': 16.0}, 'STALLED', 'abort'),
    ({'cancel': True}, 'CANCELED', 'canceled'),
])
def test_failed_or_canceled_turn_stops(server, change, expected, status):
    goal = server.goal
    if 'cancel' in change:
        goal.is_cancel_requested = True
    else:
        for name, value in change.items():
            setattr(server, name, value)
    SpinServer.tick(server)
    result = server.result.set_result.call_args.args[0]
    assert not result.success
    assert result.outcome == expected
    getattr(goal, status).assert_called_once_with()
    server.velocity.publish.assert_called_once_with(Twist())
