"""The berm states wait for acknowledgement and ignore stale service replies."""

from concurrent.futures import Future
from unittest.mock import Mock

import pytest
from std_srvs.srv import SetBool

from robot_super_intelligence.outcomes import Outcome
from robot_super_intelligence.states import DisableBermObstacle, EnableBermObstacle


@pytest.mark.parametrize('state_type, enabled, expected', [
    (EnableBermObstacle, True, Outcome.BERM_OBSTACLE_ENABLED),
    (DisableBermObstacle, False, Outcome.BERM_OBSTACLE_DISABLED),
])
def test_waits_for_confirmation_without_motion(state_type, enabled, expected):
    client = Mock()
    client.call_async.return_value = Future()
    state = state_type(client)
    dispatch, complete = Mock(), Mock()
    state.enter()
    state.start(dispatch, complete)
    client.call_async.assert_called_once_with(SetBool.Request(data=enabled))
    complete.assert_not_called()
    client.call_async.return_value.set_result(SetBool.Response(success=True))
    complete.assert_called_once_with(expected)
    assert state.outcomes == {expected, Outcome.FAILED}
    dispatch.assert_not_called()


@pytest.mark.parametrize('failure', ['unavailable', 'send', 'reply', 'rejected', 'canceled'])
def test_failure_never_reports_success(failure):
    client = Mock()
    client.service_is_ready.return_value = failure != 'unavailable'
    future = Future()
    client.call_async.return_value = future
    if failure == 'send':
        client.call_async.side_effect = RuntimeError('send failed')
    complete = Mock()
    DisableBermObstacle(client).start(Mock(), complete)
    if failure == 'unavailable':
        client.call_async.assert_not_called()
    elif failure == 'reply':
        future.set_exception(RuntimeError('reply failed'))
    elif failure == 'rejected':
        future.set_result(SetBool.Response(success=False, message='No berm marker'))
    elif failure == 'canceled':
        future.cancel()
    complete.assert_called_once_with(Outcome.FAILED)


def test_late_response_cannot_complete_a_later_visit():
    first, second = Future(), Future()
    first.set_running_or_notify_cancel()  # Already in flight when the state is canceled.
    client = Mock()
    client.call_async.side_effect = [first, second]
    state = EnableBermObstacle(client)
    old, current = Mock(), Mock()
    state.start(Mock(), old)
    state.cancel()
    state.enter()
    state.start(Mock(), current)
    first.set_result(SetBool.Response(success=True))
    old.assert_not_called()
    current.assert_not_called()
    second.set_result(SetBool.Response(success=True))
    current.assert_called_once_with(Outcome.BERM_OBSTACLE_ENABLED)
