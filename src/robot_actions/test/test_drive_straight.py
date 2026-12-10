"""Verify signed progress and stop commands without a moving robot."""

import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from geometry_msgs.msg import Twist
from rclpy.action import GoalResponse
from rclpy.time import Time
from robot_action_interfaces.action import DriveStraight

from robot_actions.drive_straight import DriveStraightServer


@pytest.fixture
def server(monkeypatch):
    monkeypatch.setattr('robot_actions.drive_straight.time.monotonic', lambda: 20.0)
    node = SimpleNamespace(
        busy=False, goal=Mock(is_cancel_requested=False, request=DriveStraight.Goal(distance=0.75)),
        get_clock=Mock(), get_logger=Mock(), velocity=Mock(), result=Mock(),
        get_parameter=Mock(return_value=SimpleNamespace(value=0.2)),
        accepted_at=19.9, odom_received=20.0, position=(1.0, 2.0),
        yaw=-math.pi / 2, frame=('odom', 'base_link'), start_position=None, traveled=0.0,
    )
    node.finish = lambda outcome: DriveStraightServer.finish(node, outcome)
    node.get_clock.return_value.now.return_value = Time(seconds=10)
    return node


@pytest.mark.parametrize('direction', [1, -1])
def test_progress_is_signed_and_projected_along_initial_heading(server, direction):
    goal = server.goal
    goal.request.distance *= direction
    assert DriveStraightServer.on_goal(server, goal.request) == GoalResponse.ACCEPT
    DriveStraightServer.tick(server)
    command = server.velocity.publish.call_args.args[0]
    assert command.linear.x == 0.2 * direction
    assert command.angular.z == 0.0

    server.position = (2.0, 2.0 - 0.5 * direction)
    DriveStraightServer.tick(server)
    assert goal.publish_feedback.call_args.args[0].traveled_distance == pytest.approx(0.5 * direction)
    assert server.goal is goal

    server.position = (2.0, 2.0 - 0.76 * direction)
    DriveStraightServer.tick(server)
    result = server.result.set_result.call_args.args[0]
    assert result.success
    assert result.traveled_distance == pytest.approx(0.76 * direction)
    goal.succeed.assert_called_once_with()
    server.velocity.publish.assert_called_with(Twist())


@pytest.mark.parametrize('outcome', ['CANCELED', 'ODOMETRY_LOST', 'TIMED_OUT'])
def test_drive_stops_on_cancel_or_feedback_failure(server, outcome):
    goal = server.goal
    assert DriveStraightServer.on_goal(server, goal.request) == GoalResponse.ACCEPT
    DriveStraightServer.tick(server)
    if outcome == 'CANCELED':
        goal.is_cancel_requested = True
    elif outcome == 'ODOMETRY_LOST':
        server.odom_received = 19.0
    else:
        server.get_clock.return_value.now.return_value = Time(seconds=30)
    DriveStraightServer.tick(server)
    result = server.result.set_result.call_args.args[0]
    assert not result.success
    assert result.outcome == outcome
    server.velocity.publish.assert_called_with(Twist())
