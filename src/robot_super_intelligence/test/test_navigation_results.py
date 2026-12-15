"""Navigation result categories survive delegation and source release."""

from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose

from robot_super_intelligence.child_operation import ChildOperation
from robot_super_intelligence.operations import DigOperation, DumpOperation, NavigationOperation


@pytest.mark.parametrize('code, expected', [
    (208, 'PLANNING_FAILED'),
    (106, 'PLANNING_FAILED'),
    (105, 'POSSIBLY_BEACHED'),
    *[(code, 'NAVIGATION_IMPOSSIBLE') for code in (
        0, 100, 101, 102, 103, 104, 107, 200, 201, 202, 203, 204, 205, 206, 207, 999,
    )],
])
def test_navigation_error_code_categories(code, expected):
    response = SimpleNamespace(status=GoalStatus.STATUS_ABORTED,
                               result=SimpleNamespace(error_code=code))
    assert NavigationOperation(None).result_outcome(response) == expected


def test_missing_navigation_error_code_is_impossible():
    response = SimpleNamespace(status=GoalStatus.STATUS_ABORTED, result=SimpleNamespace())
    assert NavigationOperation(None).result_outcome(response) == 'NAVIGATION_IMPOSSIBLE'


def test_successful_navigation_remains_success():
    response = SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,
                               result=SimpleNamespace(error_code=0))
    assert NavigationOperation(None).result_outcome(response) == 'SUCCESS'


@pytest.mark.parametrize('operation_type', [DigOperation, DumpOperation])
@pytest.mark.parametrize('status, success, expected', [
    (GoalStatus.STATUS_SUCCEEDED, True, 'SUCCESS'),
    (GoalStatus.STATUS_SUCCEEDED, False, 'CHILD_FAILED'),
    (GoalStatus.STATUS_ABORTED, True, 'CHILD_FAILED'),
    (GoalStatus.STATUS_CANCELED, False, 'CHILD_FAILED'),
])
def test_dig_dump_results_keep_existing_semantics(operation_type, status, success, expected):
    response = SimpleNamespace(status=status, result=SimpleNamespace(success=success))
    assert operation_type(None).result_outcome(response) == expected


@pytest.mark.parametrize('code, expected', [
    (208, 'PLANNING_FAILED'), (106, 'PLANNING_FAILED'),
    (105, 'POSSIBLY_BEACHED'), (202, 'NAVIGATION_IMPOSSIBLE'),
])
@pytest.mark.parametrize('reason', ['', 'CANCELED', 'ESTOP', 'TIME_LIMIT_REACHED'])
def test_child_reports_category_after_source_release_and_preserves_stop_reason(code, expected, reason):
    operation = NavigationOperation(None)
    operation.client = Mock()
    response_future, result_future = Future(), Future()
    cancel_future = Future()
    cancel_future.set_result(SimpleNamespace(goals_canceling=[object()]))
    goal = SimpleNamespace(accepted=True,
                           get_result_async=Mock(return_value=result_future),
                           cancel_goal_async=Mock(return_value=cancel_future))
    response_future.set_result(goal)
    operation.client.send_goal_async.return_value = response_future
    releases = []

    def select(source, callback):
        if source:
            callback(None)
        else:
            releases.append(callback)

    control = SimpleNamespace(select=Mock(side_effect=select))
    complete, failed, idle = Mock(), Mock(), Mock()
    child = ChildOperation(Mock(), control, {NavigateToPose.Goal: operation},
                           Mock(), failed, idle)
    request = NavigateToPose.Goal()
    request.pose.header.frame_id = 'map'
    request.pose.pose.orientation.w = 1.0
    child.start(request, complete)
    assert operation.client.send_goal_async.call_args.args[0] is request
    assert child.goal is goal
    if reason:
        child.cancel(reason)
        goal.cancel_goal_async.assert_called_once()
    result_future.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_ABORTED, result=SimpleNamespace(error_code=code)))
    complete.assert_not_called()
    idle.assert_not_called()
    assert child.active
    control.select.assert_called_with('', releases[0])
    releases[0](None)
    complete.assert_called_once_with(reason or expected)
    idle.assert_called_once()
    failed.assert_not_called()
    assert not child.active
