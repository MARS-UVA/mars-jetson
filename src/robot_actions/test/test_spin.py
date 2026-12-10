"""Tests for signed odometry turns and terminal stop commands."""

import math
from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import Twist
import pytest
from robot_action_interfaces.action import Spin

from robot_actions.spin import TURN_SPEED, SpinServer


@pytest.fixture
def server(monkeypatch):
    monkeypatch.setattr('robot_actions.spin.time.monotonic', lambda: 20.0)
    node = SimpleNamespace(
        goal=Mock(is_cancel_requested=False, request=Spin.Goal(angle=math.pi / 2)),
        velocity=Mock(), result=Mock(), get_logger=Mock(), odom_received=20.0,
        yaw=0.0, previous_yaw=0.0, turned_angle=0.0, started=19.0,
        target_angle=None, progress_error=math.pi / 2, progress_time=19.0,
    )
    node.command_turn = lambda error: SpinServer.command_turn(node, error)
    node.finish = lambda outcome: SpinServer.finish(node, outcome)
    return node


@pytest.mark.parametrize('direction', [1, -1])
def test_turn_crosses_yaw_wrap_and_reports_signed_turn(server, direction):
    server.goal.request.angle *= direction
    server.previous_yaw = math.radians(170 * direction)
    server.yaw = math.radians(-170 * direction)
    SpinServer.tick(server)
    assert server.turned_angle == pytest.approx(math.radians(20 * direction))
    command = server.velocity.publish.call_args.args[0]
    assert command.linear.x == 0.0
    assert command.angular.z == TURN_SPEED * direction

    # Keep the same speed near the target.
    server.yaw = math.radians(-101 * direction)
    SpinServer.tick(server)
    assert server.velocity.publish.call_args.args[0].angular.z == TURN_SPEED * direction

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


def test_absolute_goal_uses_shortest_turn_across_yaw_wrap(server):
    server.yaw = math.radians(170)
    server.goal.request = Spin.Goal(index=Spin.Goal.ABSOLUTE, angle=math.radians(-170))
    SpinServer.tick(server)
    assert server.target_angle == pytest.approx(math.radians(20))
    assert server.velocity.publish.call_args.args[0].angular.z == TURN_SPEED
    server.yaw = math.radians(-169)
    SpinServer.tick(server)
    assert server.result.set_result.call_args.args[0].success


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
