"""Bruno early-dump arm, drum, and Spin action sequencing."""

import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from nav_msgs.msg import Odometry
from robot_action_interfaces.action import Spin
from serial_msgs.msg import Position

from robot_super_intelligence.machines import EarlyDumpTestMachine, MACHINES
from robot_super_intelligence.outcomes import Outcome
from robot_super_intelligence.states import (
    BrunoEarlyDump, RunEnd, TraverseToCenterBerm, TraverseToConstruction,
)

from fake_io import FakeIO


def start(*, odom=True, yaw=0.0, arms=0.9, **kwargs):
    io = FakeIO()
    state = BrunoEarlyDump(**kwargs)
    io.run_setup([state])
    if odom:
        odometry = Odometry()
        odometry.header.frame_id = 'odom'
        odometry.pose.pose.orientation.z = math.sin(yaw / 2)
        odometry.pose.pose.orientation.w = math.cos(yaw / 2)
        io.feed('spin/odom', odometry)
    if arms is not None:
        io.feed('position', Position(front_actuator_position=arms, back_actuator_position=arms))
    dispatch = Mock()
    outcomes = io.start(state, dispatch)
    return SimpleNamespace(io=io, state=state, dispatch=dispatch, outcomes=outcomes)


def begin_turn(run):
    run.io.grant()
    run.io.feed('position', Position(front_actuator_position=0.5, back_actuator_position=0.5))
    run.io.advance(0.1)
    return turn_request(run)


def turn_request(run):
    assert run.io._lease is None
    goal, complete = run.dispatch.call_args.args
    assert isinstance(goal, Spin.Goal)
    assert goal.index == Spin.Goal.ABSOLUTE
    assert run.dispatch.call_args.kwargs == dict(include_result=True)
    return goal, complete


def drums(io):
    return [command for command in io.arm_commands if command[2] or command[3]]


@pytest.mark.parametrize('angle, measured', [(math.pi / 2, 1.61), (-math.pi / 2, -1.61)])
def test_early_dump_releases_outputs_for_both_turns_and_returns_to_start_yaw(angle, measured):
    yaw = math.radians(135)
    run = start(yaw=yaw, turn_angle=angle, drums='front')
    goal, complete = begin_turn(run)
    assert goal.angle == pytest.approx(math.remainder(yaw + angle, math.tau))
    assert any(command[0] > 0 for command in run.io.arm_commands)
    assert drums(run.io) == []

    complete('SUCCESS', Spin.Result(success=True, turned_angle=measured, outcome='SUCCEEDED'))
    run.io.grant()
    run.io.advance(run.state.dump_time_sec + 0.1)
    assert set(drums(run.io)) == {(0.0, 0.0, -1.0, 0.0)}

    goal, complete = turn_request(run)
    assert goal.angle == pytest.approx(yaw)
    assert run.io.releases == 2
    assert run.io.arm_commands[-1] == (0.0,) * 4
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
    assert drums(run.io) == []
    assert run.io.pending_acquire is None


def test_missing_fresh_yaw_before_turn_fails():
    run = start()
    run.io.grant()
    run.io.advance(0.5)
    run.io.feed('position', Position(front_actuator_position=0.5, back_actuator_position=0.5))
    run.io.advance(0.2)
    assert run.outcomes == [Outcome.FAILED]
    run.dispatch.assert_not_called()
    assert drums(run.io) == []


def test_missing_odometry_at_start_fails_without_moving():
    run = start(odom=False)
    run.io.advance(1.9)
    assert run.outcomes == []
    run.io.advance(0.2)
    assert run.outcomes == [Outcome.FAILED]
    assert run.io.pending_acquire is None
    assert run.io.arm_commands == []


def test_missing_arm_feedback_fails_without_moving():
    run = start(arms=None)
    run.io.grant()
    run.io.advance(0.7)
    assert run.outcomes == [Outcome.FAILED]
    assert all(command == (0.0,) * 4 for command in run.io.arm_commands)


def test_refused_lease_fails():
    run = start()
    run.io.deny(RuntimeError('A dispatched operation owns the outputs'))
    assert run.outcomes == [Outcome.FAILED]


def test_late_spin_result_after_cancel_starts_nothing():
    run = start()
    _, complete = begin_turn(run)
    run.state.cancel()
    complete('SUCCESS', Spin.Result(success=True, turned_angle=1.61, outcome='SUCCEEDED'))
    assert run.io.pending_acquire is None
    assert drums(run.io) == []
    assert run.outcomes == []


@pytest.mark.parametrize('kwargs', [
    dict(dump_time_sec=2.9), dict(dump_time_sec=5.1), dict(drums='middle'),
    dict(turn_angle=0.0), dict(turn_angle=math.pi), dict(arm_target=1.5),
    dict(arm_speed=0.0), dict(startup_timeout_sec=0.0),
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
