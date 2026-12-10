"""Bruno early-dump arm, drum, and Spin action sequencing."""

import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from nav_msgs.msg import Odometry
from robot_action_interfaces.action import EmptyDrums, RaiseArms, Spin

from robot_super_intelligence.machines import EarlyDumpTestMachine, MACHINES
from robot_super_intelligence.outcomes import Outcome
from robot_super_intelligence.states import (
    BrunoEarlyDump, RunEnd, TraverseToCenterBerm, TraverseToConstruction,
)

from fake_io import FakeIO


def start(*, odom=True, yaw=0.0, **kwargs):
    io = FakeIO()
    state = BrunoEarlyDump(**kwargs)
    io.run_setup([state])
    if odom:
        odometry = Odometry()
        odometry.header.frame_id = 'odom'
        odometry.pose.pose.orientation.z = math.sin(yaw / 2)
        odometry.pose.pose.orientation.w = math.cos(yaw / 2)
        io.feed('spin/odom', odometry)
    dispatch = Mock()
    outcomes = io.start(state, dispatch)
    return SimpleNamespace(io=io, state=state, dispatch=dispatch, outcomes=outcomes)


def begin_turn(run):
    goal, complete = run.dispatch.call_args.args
    assert goal == RaiseArms.Goal(index=RaiseArms.Goal.BRUNO_INDEX, target_position=0.6)
    assert not run.io.lease_busy
    complete('SUCCESS')
    return turn_request(run)


def turn_request(run):
    assert run.io._lease is None
    goal, complete = run.dispatch.call_args.args
    assert isinstance(goal, Spin.Goal)
    assert goal.index == Spin.Goal.ABSOLUTE
    assert run.dispatch.call_args.kwargs == dict(include_result=True)
    return goal, complete


@pytest.mark.parametrize('angle, measured', [(math.pi / 2, 1.61), (-math.pi / 2, -1.61)])
def test_early_dump_dispatches_empty_drums_between_absolute_turns(angle, measured):
    yaw = math.radians(135)
    run = start(yaw=yaw, turn_angle=angle, drums='front')
    goal, complete = begin_turn(run)
    assert goal.angle == pytest.approx(math.remainder(yaw + angle, math.tau))
    assert run.io.arm_commands == []

    complete('SUCCESS', Spin.Result(success=True, turned_angle=measured, outcome='SUCCEEDED'))
    goal, complete = run.dispatch.call_args.args
    assert goal == EmptyDrums.Goal(index=EmptyDrums.Goal.BRUNO_INDEX, front_drum=True,
                                  duration_sec=4.0, speed=1.0)
    assert not run.io.lease_busy
    complete('SUCCESS')

    goal, complete = turn_request(run)
    assert goal.angle == pytest.approx(yaw)
    assert run.io.arm_commands == []
    complete('SUCCESS', Spin.Result(success=True, turned_angle=-measured, outcome='SUCCEEDED'))
    assert run.outcomes == [Outcome.EARLY_DUMP_SUCCESS]


@pytest.mark.parametrize('reason, expected', [
    ('STALLED', Outcome.POSSIBLY_BEACHED),
    ('TIMED_OUT', Outcome.POSSIBLY_BEACHED),
    ('ODOMETRY_LOST', Outcome.FAILED),
])
def test_failed_turn_never_starts_the_drums(reason, expected):
    run = start()
    _, complete = begin_turn(run)
    complete('CHILD_FAILED', Spin.Result(outcome=reason))
    assert run.outcomes == [expected]
    assert run.dispatch.call_count == 2
    assert run.io.pending_acquire is None


def test_missing_fresh_yaw_before_turn_fails():
    run = start()
    _, complete = run.dispatch.call_args.args
    run.io.advance(0.7)
    complete('SUCCESS')
    assert run.outcomes == [Outcome.FAILED]
    assert run.dispatch.call_count == 1


def test_missing_odometry_at_start_fails_without_moving():
    run = start(odom=False)
    run.io.advance(1.9)
    assert run.outcomes == []
    run.io.advance(0.2)
    assert run.outcomes == [Outcome.FAILED]
    assert run.io.pending_acquire is None
    assert run.io.arm_commands == []


def test_raise_arms_failure_ends_before_the_turn():
    run = start()
    _, complete = run.dispatch.call_args.args
    complete('CHILD_FAILED')
    assert run.outcomes == [Outcome.FAILED]
    assert run.dispatch.call_count == 1


def test_empty_drums_failure_ends_before_return_turn():
    run = start()
    _, complete = begin_turn(run)
    complete('SUCCESS', Spin.Result(success=True))
    goal, complete = run.dispatch.call_args.args
    assert isinstance(goal, EmptyDrums.Goal)
    complete('CHILD_FAILED')
    assert run.outcomes == [Outcome.FAILED]
    assert run.dispatch.call_count == 3


def test_late_spin_result_after_cancel_starts_nothing():
    run = start()
    _, complete = begin_turn(run)
    run.state.cancel()
    complete('SUCCESS', Spin.Result(success=True, turned_angle=1.61, outcome='SUCCEEDED'))
    assert run.io.pending_acquire is None
    assert run.dispatch.call_count == 2
    assert run.outcomes == []


@pytest.mark.parametrize('kwargs', [
    dict(dump_time_sec=2.9), dict(dump_time_sec=5.1), dict(drums='middle'),
    dict(turn_angle=0.0), dict(turn_angle=math.pi), dict(arm_target=1.5),
    dict(startup_timeout_sec=0.0),
])
def test_invalid_configuration_is_rejected(kwargs):
    with pytest.raises(ValueError):
        BrunoEarlyDump(**kwargs)


@pytest.mark.parametrize('name', ['early_dump_test', 'early_dump_test_direct'])
def test_early_dump_machine_names_select_the_same_gazebo_test(name):
    cls = MACHINES[name]
    assert cls is EarlyDumpTestMachine
    berm = object()
    construction = object()
    markers = SimpleNamespace(construction_goal=lambda: construction, berm_goal=lambda: berm)
    request = SimpleNamespace(time_limit_sec=60.0)
    assert cls.valid(request, markers)
    assert not cls.valid(request, None)
    assert not cls.valid(
        request, SimpleNamespace(construction_goal=lambda: construction, berm_goal=lambda: None))
    assert not cls.valid(
        request, SimpleNamespace(construction_goal=lambda: None, berm_goal=lambda: berm))
    machine = cls.from_goal(request, markers)
    for step, state in machine.states.items():
        if step is not machine.end_state:
            assert all((step, outcome) in machine.transitions for outcome in state.outcomes)
    assert machine.states[TraverseToCenterBerm].goal_provider() is berm
    assert machine.states[TraverseToConstruction].goal_provider() is construction
