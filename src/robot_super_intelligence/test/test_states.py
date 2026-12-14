"""State configuration, navigation dispatch, and standalone pose validation."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from robot_action_interfaces.action import NavigateToRegion, RaiseArms
from robot_action_interfaces.msg import GoalTolerance
from robot_super_intelligence.states.state import State
from robot_super_intelligence.states import (
    Traverse, TraverseToConstruction, TraverseToExcavation, Excavate, DumpMaterial,
    TraverseToStart, TraverseToCenterBerm, IsBeached, RaiseArmsFully,
)
from robot_super_intelligence.machines import RunStartMachine
from robot_super_intelligence.outcomes import Outcome
from robot_super_intelligence.operations import NavigationOperation


@pytest.mark.parametrize('field,value', [
    ('frame', ''), ('position', float('nan')), ('orientation', 2.0), ('orientation', 0.0),
])
def test_traverse_rejects_invalid_poses(field, value):
    state = NavigationOperation(None)
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.orientation.w = 1.0
    assert state.valid(goal)
    if field == 'frame':
        goal.pose.header.frame_id = value
    elif field == 'position':
        goal.pose.pose.position.x = value
    else:
        goal.pose.pose.orientation.w = value
    assert not state.valid(goal)


@pytest.mark.parametrize('state_type', [State, Traverse])
def test_incomplete_states_are_abstract(state_type):
    with pytest.raises(TypeError):
        state_type()


@pytest.mark.parametrize('state_type', [
    TraverseToConstruction, TraverseToExcavation, Excavate, DumpMaterial,
    TraverseToStart, TraverseToCenterBerm,
])
def test_states_require_configuration(state_type):
    with pytest.raises(TypeError):
        state_type()
    with pytest.raises(ValueError):
        state_type(None)


@pytest.mark.parametrize('state_type, expected', [
    (TraverseToConstruction, Outcome.CONSTRUCTION_REACHED),
    (TraverseToExcavation, Outcome.EXCAVATION_REACHED),
    (TraverseToStart, Outcome.START_REACHED),
    (TraverseToCenterBerm, Outcome.BERM_REACHED),
])
def test_configured_traversal_dispatches_and_maps_result(state_type, expected):
    target = PoseStamped()
    state = state_type(lambda: target)
    dispatch, complete = Mock(), Mock()
    state.start(dispatch, complete)
    goal, callback = dispatch.call_args.args
    assert isinstance(goal, NavigateToRegion.Goal)
    assert goal.target_pose == target
    if state_type == TraverseToConstruction:
        assert goal.tolerance == GoalTolerance(x=0.15, y=0.50, require_heading=False)
    else:
        assert goal.tolerance == GoalTolerance(x=0.20, y=0.20, yaw=0.20, require_heading=True)
    assert goal.tolerance is not state.tolerance
    complete.assert_not_called()
    callback('SUCCESS')
    complete.assert_called_once_with(expected)


@pytest.mark.parametrize('state_type', [
    TraverseToConstruction, TraverseToExcavation, TraverseToStart, TraverseToCenterBerm,
])
@pytest.mark.parametrize('result, expected', [
    ('PLANNING_FAILED', Outcome.PLANNING_FAILED),
    ('POSSIBLY_BEACHED', Outcome.POSSIBLY_BEACHED),
    ('NAVIGATION_IMPOSSIBLE', Outcome.NAVIGATION_IMPOSSIBLE),
    ('CHILD_FAILED', Outcome.NAVIGATION_IMPOSSIBLE),
    ('SERVER_UNAVAILABLE', Outcome.NAVIGATION_IMPOSSIBLE),
    ('INVALID_GOAL', Outcome.NAVIGATION_IMPOSSIBLE),
    ('GOAL_REJECTED', Outcome.NAVIGATION_IMPOSSIBLE),
])
def test_traversal_preserves_navigation_failure_category(state_type, result, expected):
    dispatch, complete = Mock(), Mock()
    state_type(lambda: PoseStamped()).start(dispatch, complete)
    _, callback = dispatch.call_args.args
    callback(result)
    complete.assert_called_once_with(expected)
    assert expected in state_type.outcomes


def test_is_beached_boilerplate_reports_not_beached_without_dispatch():
    dispatch, complete = Mock(), Mock()
    state = IsBeached()
    state.enter()
    state.start(dispatch, complete)
    dispatch.assert_not_called()
    complete.assert_called_once_with(Outcome.NOT_BEACHED)
    assert IsBeached.outcomes == {Outcome.NOT_BEACHED}


def test_destination_lost_after_acceptance_is_a_runtime_failure():
    dispatch, complete = Mock(), Mock()
    TraverseToConstruction(lambda: None).start(dispatch, complete)
    dispatch.assert_not_called()
    complete.assert_called_once_with(Outcome.FAILED)


@pytest.mark.parametrize('result, expected', [
    ('SUCCESS', Outcome.ARMS_FULLY_RAISED),
    ('CHILD_FAILED', Outcome.FAILED),
])
def test_raise_arms_fully_dispatches_and_maps_result(result, expected):
    dispatch, complete = Mock(), Mock()
    RaiseArmsFully().start(dispatch, complete)
    goal, callback = dispatch.call_args.args
    assert goal == RaiseArms.Goal(index=RaiseArms.Goal.BRUNO_INDEX, height=1.0)
    complete.assert_not_called()
    callback(result)
    complete.assert_called_once_with(expected)


def test_run_start_validates_and_constructs_configured_states():
    request = SimpleNamespace(time_limit_sec=10.0)
    target = PoseStamped()
    markers = SimpleNamespace(construction_goal=lambda: target)
    assert RunStartMachine.valid(request, markers)
    machine = RunStartMachine.from_goal(request, markers)
    traversal = machine.states[TraverseToConstruction]
    assert traversal.goal_provider() is target
    markers = SimpleNamespace(construction_goal=lambda: None)
    assert not RunStartMachine.valid(request, markers)
