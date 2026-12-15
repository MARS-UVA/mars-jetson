"""Exercise the region server with a namespaced Nav2 stand-in and synthetic TF."""

import math
from pathlib import Path
import runpy
import time
from uuid import uuid4

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, Quaternion, TransformStamped
from nav2_msgs.action import NavigateToPose
import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.task import Future
from robot_action_interfaces.action import NavigateToRegion
from robot_action_interfaces.msg import GoalTolerance


REGION = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'scripts/navigate_to_region.py'))


def heading(degrees):
    angle = math.radians(degrees) / 2
    return Quaternion(z=math.sin(angle), w=math.cos(angle))


@pytest.fixture
def request_goal():
    goal = NavigateToRegion.Goal(tolerance=GoalTolerance(x=0.15, y=0.50))
    goal.target_pose.header.frame_id = 'test_map'
    goal.target_pose.pose.orientation = heading(90)
    return goal


def test_region_uses_frame_axes_and_wraps_heading(request_goal):
    current = Pose()
    current.position.x, current.position.y = 0.15, -0.50
    assert REGION['in_region'](request_goal, current)
    current.position.x = 0.16
    assert not REGION['in_region'](request_goal, current)
    current.position.x, current.position.y = 0.0, -0.51
    assert not REGION['in_region'](request_goal, current)
    current.position.y = 0.0
    request_goal.tolerance.require_heading = True
    request_goal.tolerance.yaw = math.radians(3)
    request_goal.target_pose.pose.orientation = heading(179)
    assert not REGION['in_region'](request_goal, current)
    current.orientation = heading(-179)
    assert REGION['in_region'](request_goal, current)


@pytest.mark.parametrize('field,value', [('x', -0.1), ('y', math.nan), ('yaw', math.inf)])
def test_invalid_tolerance(request_goal, field, value):
    request_goal.tolerance.require_heading = True
    setattr(request_goal.tolerance, field, value)
    assert not REGION['valid_goal'](request_goal)


@pytest.fixture
def server():
    # TF normally uses absolute topics, even for a namespaced node.
    rclpy.init(args=['--ros-args', '-r', f'__ns:=/region_test_{uuid4().hex}',
                     '-r', '/tf:=tf', '-r', '/tf_static:=tf_static'])
    node = REGION['NavigateToRegionServer']()
    try:
        node.client = ActionClient(node, NavigateToRegion, 'navigate_to_region')
        assert node.client.wait_for_server(timeout_sec=3)
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def set_x(server, x):
    tf = TransformStamped(child_frame_id='base_link')
    tf.header.frame_id = 'test_map'
    tf.transform.translation.x = x
    server.buffer.set_transform_static(tf, 'test')


def until(server, condition):
    deadline = time.monotonic() + 5
    while not condition():
        assert time.monotonic() < deadline, 'Timed out waiting for action callback'
        rclpy.spin_once(server, timeout_sec=0.05)


def wait(server, future):
    until(server, future.done)
    return future.result()


def test_already_inside_needs_no_nav2(server, request_goal):
    set_x(server, 0.1)
    handle = wait(server, server.client.send_goal_async(request_goal))
    response = wait(server, handle.get_result_async())
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    assert response.result.success


def test_stale_pose_cannot_complete_a_goal(server, request_goal):
    tf = TransformStamped(child_frame_id='base_link')
    tf.header.frame_id = 'test_map'
    tf.header.stamp.sec = 1
    server.buffer.set_transform(tf, 'test')
    handle = wait(server, server.client.send_goal_async(request_goal))
    response = wait(server, handle.get_result_async())
    assert response.status == GoalStatus.STATUS_ABORTED
    assert response.result.outcome == 'FRAME_UNAVAILABLE'


@pytest.mark.parametrize('case,outcome', [
    ('arrival', 'SUCCEEDED'),
    ('drift', 'OUTSIDE_REGION'),
    ('nav2_stopped_short', 'OUTSIDE_REGION'),
    ('client_cancel', 'CANCELED'),
    ('lost_tf', 'FRAME_UNAVAILABLE'),
    ('nav2_abort', 'NAVIGATION_FAILED'),
    ('no_path', 'NO_VALID_PATH'),
    ('no_control', 'NO_VALID_CONTROL'),
    ('no_progress', 'FAILED_TO_MAKE_PROGRESS'),
])
def test_navigation_handoff(server, request_goal, case, outcome):
    child = []
    release = Future()

    async def execute(handle):
        child.append(handle)
        await release
        if handle.is_cancel_requested:
            handle.canceled()
        elif case in ('nav2_abort', 'no_path', 'no_control', 'no_progress'):
            handle.abort()
        else:
            handle.succeed()
        code = {'no_path': 208, 'no_control': 106, 'no_progress': 105}.get(case, 0)
        return NavigateToPose.Result(error_code=code)

    nav2 = ActionServer(server, NavigateToPose, 'navigate_to_pose', execute,
                        cancel_callback=lambda _: CancelResponse.ACCEPT)
    assert server.navigator.wait_for_server(timeout_sec=3)
    set_x(server, 0.19)
    feedback = []
    handle = wait(server, server.client.send_goal_async(request_goal, feedback.append))
    result = handle.get_result_async()
    until(server, lambda: child and feedback)
    assert child[0].request.pose == request_goal.target_pose
    assert feedback[0].feedback.current_pose.header.frame_id == 'test_map'
    assert not wait(server, server.client.send_goal_async(request_goal)).accepted

    if case in ('arrival', 'drift', 'client_cancel', 'lost_tf'):
        if case == 'client_cancel':
            wait(server, handle.cancel_goal_async())
        elif case == 'lost_tf':
            server.base_frame = 'missing_frame'
        else:
            set_x(server, 0.1)
        until(server, lambda: child[0].is_cancel_requested)
        assert not result.done()
        if case == 'drift':
            set_x(server, 0.19)
    release.set_result(None)
    response = wait(server, result)
    assert response.result.outcome == outcome
    assert response.result.success == (outcome == 'SUCCEEDED')
    if case == 'client_cancel':
        assert response.status == GoalStatus.STATUS_CANCELED
    nav2.destroy()
