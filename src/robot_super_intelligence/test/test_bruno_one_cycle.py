"""Bruno lines up with the wall before dumping and returns facing orange."""

from copy import deepcopy
import math
from types import SimpleNamespace
from unittest.mock import Mock

from autonomy_msgs.action import Dig, ManageRobot
from geometry_msgs.msg import PoseStamped
from robot_action_interfaces.action import DriveStraight, EmptyDrums, NavigateToRegion, RaiseArms, Spin
from robot_action_interfaces.msg import GoalTolerance

from robot_super_intelligence.machines import BrunoOneCycle, MACHINES
from robot_super_intelligence.outcomes import Outcome
from robot_super_intelligence.states import (
    AlignToBerm, BrunoTraverseToExcavation, DisableBermObstacle, EnableBermObstacle,
    RaiseArmsFully, RunEnd,
)


def pose(yaw=0.0):
    target = PoseStamped()
    target.header.frame_id = 'arena'
    target.pose.orientation.z = math.sin(yaw / 2)
    target.pose.orientation.w = math.cos(yaw / 2)
    return target


def arena():
    construction = pose(-math.pi / 2)
    construction.pose.position.y = 1.5
    berm = pose(-math.pi / 2)
    berm.pose.position.y = 0.75
    return SimpleNamespace(construction_goal=Mock(return_value=construction),
                           berm_goal=Mock(return_value=berm),
                           excavation_goal=Mock(return_value=pose()))


def test_registered_under_new_name_and_requires_all_three_markers():
    assert MACHINES['bruno_one_cycle'] is BrunoOneCycle
    assert 'one_cycle' not in MACHINES
    request = ManageRobot.Goal(routine_index=0, time_limit_sec=120.0)
    assert BrunoOneCycle.valid(request, arena())
    for provider in ('construction_goal', 'berm_goal', 'excavation_goal'):
        markers = arena()
        getattr(markers, provider).return_value = None
        assert not BrunoOneCycle.valid(request, markers)


def test_align_before_dump_then_return_orange_end_toward_excavation():
    markers = arena()
    request = ManageRobot.Goal(routine_index=0, time_limit_sec=120.0)
    machine = BrunoOneCycle.from_goal(request, markers, berm_obstacle_client=Mock())
    dispatch = Mock()
    assert machine.current is EnableBermObstacle
    machine.advance(Outcome.BERM_OBSTACLE_ENABLED)
    assert machine.state_name == 'Excavate'
    machine.state.start(dispatch, machine.advance)
    dig, on_result = dispatch.call_args.args
    assert dig == Dig.Goal(index=0)
    on_result('SUCCESS')
    assert machine.state_name == 'RaiseArmsFully'
    machine.state.start(dispatch, machine.advance)
    arms, on_result = dispatch.call_args.args
    assert arms == RaiseArms.Goal(index=RaiseArms.Goal.BRUNO_INDEX, height=1.0)
    on_result('SUCCESS')
    assert machine.state_name == 'TraverseToConstruction'
    machine.state.start(dispatch, machine.advance)
    staging, on_result = dispatch.call_args.args
    assert isinstance(staging, NavigateToRegion.Goal)
    assert staging.tolerance == GoalTolerance(x=0.15, y=0.50, require_heading=False)
    assert staging.target_pose.header.frame_id == 'arena'
    assert math.isclose(staging.target_pose.pose.position.x, 0.0, abs_tol=1e-9)
    assert math.isclose(staging.target_pose.pose.position.y, 2.40)
    assert markers.construction_goal.return_value.pose.position.y == 1.50
    assert staging.target_pose.pose.orientation == markers.berm_goal.return_value.pose.orientation
    on_result('SUCCESS')
    assert machine.current is AlignToBerm
    markers.berm_goal.return_value = pose(-math.pi / 2)
    machine.state.start(dispatch, machine.advance)
    spin, on_result = dispatch.call_args.args
    assert isinstance(spin, Spin.Goal)
    assert spin.index == Spin.Goal.ABSOLUTE
    assert spin.frame_id == 'arena'
    assert math.isclose(spin.angle, -math.pi / 2)
    assert machine.current is AlignToBerm
    assert machine.completed_cycles == 0
    on_result('SUCCESS')
    assert machine.current is DisableBermObstacle
    assert machine.restore_berm
    machine.advance(Outcome.BERM_OBSTACLE_DISABLED)
    assert machine.state_name == 'BrunoEnterBerm'
    machine.state.start(dispatch, machine.advance)
    entry, complete = dispatch.call_args.args
    assert isinstance(entry, DriveStraight.Goal)
    assert entry.target_y == 0.90 and math.isclose(entry.distance, 2.05)
    # Fully raised URDF collision envelope, rounded outward to the nearest mm.
    raised_radius = math.hypot(0.607, 0.356)
    assert entry.target_y - 0.01 - raised_radius >= 0.16
    complete('SUCCESS')
    assert machine.state_name == 'BrunoEarlyDump'
    machine.state.start(dispatch, machine.advance)
    for action in (RaiseArms, Spin, EmptyDrums, Spin):
        goal, complete = dispatch.call_args.args
        assert isinstance(goal, action.Goal)
        if action is Spin:
            complete('SUCCESS', Spin.Result(success=True))
        else:
            complete('SUCCESS')
    assert machine.state_name == 'BrunoExitBerm'
    machine.state.start(dispatch, machine.advance)
    exit_goal, complete = dispatch.call_args.args
    assert isinstance(exit_goal, DriveStraight.Goal)
    assert exit_goal.target_y == 2.40 and math.isclose(exit_goal.distance, -1.75)
    complete('SUCCESS')
    assert machine.current == 'RestoreBermObstacle'
    assert machine.state is machine.states[EnableBermObstacle]
    assert machine.restore_berm
    machine.advance(Outcome.BERM_OBSTACLE_ENABLED)
    assert not machine.restore_berm
    assert machine.current is BrunoTraverseToExcavation
    assert machine.result is None
    assert machine.completed_cycles == 1
    latest = pose(math.pi)
    latest.pose.position.x = 2.5
    latest.pose.position.y = 3.875
    original = deepcopy(latest)
    markers.excavation_goal.return_value = latest
    machine.state.start(dispatch, machine.advance)
    sent_goal, on_result = dispatch.call_args.args
    assert isinstance(sent_goal, NavigateToRegion.Goal)
    assert sent_goal.tolerance == GoalTolerance(
        x=0.50, y=0.30, yaw=math.radians(30), require_heading=True)
    assert sent_goal.target_pose.header == original.header
    assert sent_goal.target_pose.pose.position == original.pose.position
    q = sent_goal.target_pose.pose.orientation
    assert math.isclose(abs(q.w), 1.0) and math.isclose(q.z, 0.0, abs_tol=1e-9)
    assert latest == original
    on_result('SUCCESS')
    assert machine.state_name == 'RunEnd'
    machine.advance(Outcome.RUN_END)
    assert machine.done
    assert machine.result is Outcome.EXCAVATION_REACHED


def test_failed_or_missing_alignment_ends_before_dump():
    for missing in (True, False):
        markers = arena()
        machine = BrunoOneCycle.from_goal(
            ManageRobot.Goal(time_limit_sec=120.0), markers, berm_obstacle_client=Mock())
        machine.advance(Outcome.BERM_OBSTACLE_ENABLED)
        machine.advance(Outcome.EXCAVATE_SUCCESS)
        machine.advance(Outcome.ARMS_FULLY_RAISED)
        machine.advance(Outcome.CONSTRUCTION_REACHED)
        if missing:
            markers.berm_goal.return_value = None
        dispatch = Mock()
        machine.state.start(dispatch, machine.advance)
        if missing:
            dispatch.assert_not_called()
        else:
            _, complete = dispatch.call_args.args
            complete('CHILD_FAILED')
        assert machine.current is RunEnd
        assert machine.result is Outcome.FAILED
        assert machine.completed_cycles == 0


def test_failed_arm_raise_ends_before_construction_traversal():
    machine = BrunoOneCycle.from_goal(
        ManageRobot.Goal(time_limit_sec=120.0), arena(), berm_obstacle_client=Mock())
    machine.advance(Outcome.BERM_OBSTACLE_ENABLED)
    machine.advance(Outcome.EXCAVATE_SUCCESS)
    assert machine.state is machine.states[RaiseArmsFully]
    dispatch = Mock()
    machine.state.start(dispatch, machine.advance)
    _, complete = dispatch.call_args.args
    complete('CHILD_FAILED')
    assert machine.current is RunEnd
    assert machine.result is Outcome.FAILED
    assert dispatch.call_count == 1


def test_orange_heading_follows_rotated_marker_and_handles_lost_goal():
    markers = arena()
    state = BrunoTraverseToExcavation(markers.excavation_goal)
    markers.excavation_goal.return_value = pose(math.pi / 3)
    q = state.goal_provider().pose.orientation
    assert math.isclose(2 * q.w * q.z, -math.sin(math.pi / 3))
    assert math.isclose(1 - 2 * q.z**2, -math.cos(math.pi / 3))
    markers.excavation_goal.return_value = None
    dispatch, complete = Mock(), Mock()
    state.start(dispatch, complete)
    dispatch.assert_not_called()
    complete.assert_called_once_with(Outcome.FAILED)


def test_transitions_cover_all_declared_outcomes():
    machine = BrunoOneCycle.from_goal(
        ManageRobot.Goal(time_limit_sec=120.0), arena(), berm_obstacle_client=Mock())
    for name, state in machine.states.items():
        if name != machine.end_state:
            for outcome in state.outcomes:
                assert (name, outcome) in machine.transitions
