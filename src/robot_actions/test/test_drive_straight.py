"""Verify signed progress and stop commands without a moving robot."""

import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from geometry_msgs.msg import Pose, TransformStamped, Twist
from rclpy.action import GoalResponse
from rclpy.time import Time
from robot_action_interfaces.action import DriveStraight
from tf2_ros import LookupException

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
    node.pose_in_frame = lambda frame: DriveStraightServer.pose_in_frame(node, frame)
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


def start_y_goal(server, distance=0.85, target=0.90):
    request = DriveStraight.Goal(distance=distance, target_y_frame='map', target_y=target)
    server.goal.request = request
    server.tf_buffer = Mock()
    transform = TransformStamped()
    transform.transform.rotation.w = 1.0
    transform.transform.translation.y = 0.25
    server.tf_buffer.lookup_transform.return_value = transform
    assert DriveStraightServer.on_goal(server, request) == GoalResponse.ACCEPT


def update_pose(server, y, yaw=-math.pi / 2, x=0.0):
    pose = Pose()
    pose.position.x = x
    pose.position.y = y
    pose.orientation.z = math.sin(yaw / 2)
    pose.orientation.w = math.cos(yaw / 2)
    message = SimpleNamespace(header=SimpleNamespace(frame_id='odom', stamp=Time(seconds=10).to_msg()),
                              child_frame_id='base_link', pose=SimpleNamespace(pose=pose))
    DriveStraightServer.on_odometry(server, message)
    DriveStraightServer.tick(server)


@pytest.mark.parametrize('limit, start, target', [
    (0.85, 1.68, 0.90), (0.85, 1.33, 0.90), (-0.85, 0.84, 1.50),
])
def test_target_y_uses_live_map_position_from_offset_starts(server, limit, start, target):
    start_y_goal(server, limit, target)
    direction = math.copysign(1.0, limit)
    update_pose(server, start - 0.25)
    assert server.tf_buffer.lookup_transform.call_args.args[:2] == ('map', 'odom')
    assert server.velocity.publish.call_args.args[0].linear.x == direction * 0.2
    update_pose(server, target + direction * 0.05 - 0.25)
    assert 0.0 < direction * server.velocity.publish.call_args.args[0].linear.x < 0.2
    update_pose(server, target - 0.25)
    result = server.result.set_result.call_args.args[0]
    assert result.success
    assert result.traveled_distance == pytest.approx(start - target)
    server.velocity.publish.assert_called_with(Twist())


def test_target_y_rechecks_tf_during_motion(server):
    start_y_goal(server)
    update_pose(server, 1.25)
    update_pose(server, 0.70)
    assert server.goal is not None
    server.tf_buffer.lookup_transform.return_value.transform.translation.y = 0.20
    update_pose(server, 0.70)
    assert server.result.set_result.call_args.args[0].success
    server.velocity.publish.assert_called_with(Twist())


def test_target_y_uses_heading_and_position_in_rotated_frame(server):
    start_y_goal(server)
    transform = server.tf_buffer.lookup_transform.return_value
    transform.header.stamp = Time(seconds=10).to_msg()
    transform.transform.rotation.z = math.sin(-math.pi / 4)
    transform.transform.rotation.w = math.cos(-math.pi / 4)
    transform.transform.translation.y = 1.50
    update_pose(server, 0.0, yaw=0.0)
    assert server.velocity.publish.call_args.args[0].linear.x == 0.2
    update_pose(server, 0.0, yaw=0.0, x=0.595)
    assert server.result.set_result.call_args.args[0].success
    server.velocity.publish.assert_called_with(Twist())


@pytest.mark.parametrize('failure, outcome', [
    ('missing_tf', 'FRAME_UNAVAILABLE'), ('stale_tf', 'FRAME_UNAVAILABLE'),
    ('wrong_heading', 'TARGET_UNREACHABLE'), ('past_target', 'TARGET_UNREACHABLE'),
    ('limit', 'DISTANCE_LIMIT'),
])
def test_target_y_stops_on_failure(server, failure, outcome):
    start_y_goal(server)
    update_pose(server, 1.60)
    if failure == 'missing_tf':
        server.tf_buffer.lookup_transform.side_effect = LookupException('missing map')
    elif failure == 'stale_tf':
        server.tf_buffer.lookup_transform.return_value.header.stamp = Time(seconds=9).to_msg()
    if failure == 'wrong_heading':
        update_pose(server, 1.20, yaw=math.pi / 2)
    elif failure == 'past_target':
        update_pose(server, 0.60)
    elif failure == 'limit':
        update_pose(server, 0.74)
    else:
        update_pose(server, 1.20)
    result = server.result.set_result.call_args.args[0]
    assert not result.success
    assert result.outcome == outcome
    server.velocity.publish.assert_called_with(Twist())


@pytest.mark.parametrize('limit, target', [(0.0, 0.9), (0.85, math.nan)])
def test_invalid_y_goal_is_rejected(server, limit, target):
    goal = DriveStraight.Goal(distance=limit, target_y_frame='map', target_y=target)
    assert DriveStraightServer.on_goal(server, goal) == GoalResponse.REJECT
