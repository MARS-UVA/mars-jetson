"""BrunoEarlyDump sequencing, rotation modes, and failure outcomes, without ROS."""

import math
from types import SimpleNamespace

import pytest
from autonomy_msgs.action import ManageRobot
from nav_msgs.msg import Odometry
from serial_msgs.msg import Position

from robot_super_intelligence.machines import (
    MACHINES, EarlyDumpDirectTestMachine, EarlyDumpTestMachine)
from robot_super_intelligence.machines.start_berm_test import BERM_STANDOFF
from robot_super_intelligence.outcomes import Outcome
from robot_super_intelligence.states import BrunoEarlyDump, RunEnd, TraverseToCenterBerm
from robot_super_intelligence.states.bruno_early_dump import wrap, yaw_of

from fake_io import FakeIO


DT = 0.05


class Robot:
    """Simulated Bruno: yaw follows the commanded turn, arms follow arm commands."""

    def __init__(self, io, yaw=0.0, arms=0.9, turn_scale=1.0, arm_rate=0.3):
        self.io = io
        self.yaw = yaw
        self.front = self.back = arms
        self.turn_scale = turn_scale
        self.arm_rate = arm_rate
        self.odometry_on = True
        self.position_on = True
        self.auto_grant = True
        self.yaw_history = [yaw]

    def odometry(self):
        message = Odometry()
        message.header.frame_id = 'odom'
        message.pose.pose.position.x = 1.0
        message.pose.pose.position.y = 2.0
        message.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        return message

    def sense(self):
        if self.odometry_on:
            self.io.feed('odom', self.odometry())
        if self.position_on:
            self.io.feed('position', Position(
                front_actuator_position=self.front, back_actuator_position=self.back))

    def run(self, seconds):
        for _ in range(int(round(seconds / DT))):
            if self.auto_grant and self.io.pending_acquire is not None:
                self.io.grant()
            self.sense()
            self.io.advance(DT)
            if self.io._lease is not None:
                arm = self.io.arm_commands[-1] if self.io.arm_commands else (0.0,) * 4
                drive = self.io.drive_commands[-1] if self.io.drive_commands else (0.0, 0.0)
                self.front = max(0.0, self.front - arm[0] * self.arm_rate * DT)
                self.back = max(0.0, self.back - arm[1] * self.arm_rate * DT)
                self.yaw = wrap(self.yaw + drive[1] * self.turn_scale * DT)
                self.yaw_history.append(self.yaw)


class Dispatch:
    def __init__(self):
        self.goals = []

    def __call__(self, goal, on_result):
        self.goals.append(SimpleNamespace(goal=goal, answer=on_result))

    def yaw(self, index):
        return yaw_of(self.goals[index].goal.target_pose.pose.orientation)


def started(mode, robot_kwargs=None, sense=True, **state_kwargs):
    io = FakeIO()
    state = BrunoEarlyDump(mode, **state_kwargs)
    io.run_setup([state])
    robot = Robot(io, **(robot_kwargs or {}))
    if sense:
        robot.sense()
    dispatch = Dispatch()
    state.enter()
    outcomes = io.start(state, dispatch)
    return SimpleNamespace(io=io, state=state, robot=robot, dispatch=dispatch, outcomes=outcomes)


def drum_commands(io):
    return [c for c in io.arm_commands if c[2] or c[3]]


def test_direct_mode_runs_the_whole_sequence():
    t = started('direct')
    t.robot.run(15.0)
    assert t.outcomes == [Outcome.EARLY_DUMP_SUCCESS]
    assert max(t.robot.front, t.robot.back) <= 0.6
    assert max(t.robot.yaw_history) == pytest.approx(math.pi / 2, abs=0.06)
    assert t.robot.yaw == pytest.approx(0.0, abs=0.06)
    drums = drum_commands(t.io)
    assert set(drums) == {(0.0, 0.0, -1.0, -1.0)}
    assert len(drums) * 0.1 == pytest.approx(4.0, abs=0.15)
    assert t.io.arm_commands[-1] == (0.0,) * 4
    assert t.io.drive_commands[-1] == (0.0, 0.0)
    assert t.io.releases == 1  # One lease covers every step.
    assert t.dispatch.goals == []


def test_steps_happen_in_order():
    t = started('direct')
    order = []
    t.robot.run(0.1)
    for _ in range(300):
        t.robot.run(DT)
        last_arm = t.io.arm_commands[-1] if t.io.arm_commands else (0.0,) * 4
        last_drive = t.io.drive_commands[-1] if t.io.drive_commands else (0.0, 0.0)
        phase = ('raise' if last_arm[0] or last_arm[1] else
                 'spin' if last_arm[2] or last_arm[3] else
                 'turn' if last_drive[1] else None)
        if phase and (not order or order[-1] != phase):
            order.append(phase)
    assert order == ['raise', 'turn', 'spin', 'turn']


def test_nav_mode_releases_outputs_for_each_navigation_goal():
    t = started('nav')
    t.robot.run(2.0)
    assert len(t.dispatch.goals) == 1
    goal = t.dispatch.goals[0].goal
    assert goal.operation == ManageRobot.Goal.NAVIGATE
    assert goal.target_pose.header.frame_id == 'odom'
    position = goal.target_pose.pose.position
    assert (position.x, position.y) == (1.0, 2.0)
    assert t.dispatch.yaw(0) == pytest.approx(math.pi / 2)
    assert t.io._lease is None and t.io.releases == 1
    assert drum_commands(t.io) == []

    t.dispatch.goals[0].answer('SUCCESS')
    t.robot.run(5.0)
    assert len(drum_commands(t.io)) * 0.1 == pytest.approx(4.0, abs=0.15)
    assert len(t.dispatch.goals) == 2
    assert t.dispatch.yaw(1) == pytest.approx(0.0)
    back = t.dispatch.goals[1].goal.target_pose.pose.position
    assert (back.x, back.y) == (1.0, 2.0)
    assert t.io._lease is None and t.io.releases == 2
    assert t.outcomes == []

    t.dispatch.goals[1].answer('SUCCESS')
    assert t.outcomes == [Outcome.EARLY_DUMP_SUCCESS]


@pytest.mark.parametrize('result', ['POSSIBLY_BEACHED', 'PLANNING_FAILED',
                                    'NAVIGATION_IMPOSSIBLE', 'CHILD_FAILED'])
def test_nav_rotation_failure_is_possibly_beached(result):
    t = started('nav')
    t.robot.run(2.0)
    t.dispatch.goals[0].answer(result)
    assert t.outcomes == [Outcome.POSSIBLY_BEACHED]
    assert drum_commands(t.io) == []
    assert t.io.pending_acquire is None


def test_nav_return_rotation_failure_is_possibly_beached():
    t = started('nav')
    t.robot.run(2.0)
    t.dispatch.goals[0].answer('SUCCESS')
    t.robot.run(5.0)
    t.dispatch.goals[1].answer('POSSIBLY_BEACHED')
    assert t.outcomes == [Outcome.POSSIBLY_BEACHED]
    assert drum_commands(t.io)


def test_direct_rotation_that_stalls_is_possibly_beached():
    t = started('direct', robot_kwargs=dict(turn_scale=0.0))
    t.robot.run(8.0)
    assert t.outcomes == [Outcome.POSSIBLY_BEACHED]
    assert t.io.drive_commands[-1] == (0.0, 0.0)
    assert drum_commands(t.io) == []
    assert t.io.releases == 1


def test_direct_rotation_that_runs_out_of_time_is_possibly_beached():
    t = started('direct', robot_kwargs=dict(turn_scale=0.1), rotation_timeout_sec=6.0)
    t.robot.run(10.0)
    assert t.outcomes == [Outcome.POSSIBLY_BEACHED]
    assert 0.2 < t.robot.yaw < math.pi / 2


def test_direct_rotation_takes_the_short_way_across_pi():
    start = math.radians(170.0)
    t = started('direct', robot_kwargs=dict(yaw=start))
    t.robot.run(15.0)
    assert t.outcomes == [Outcome.EARLY_DUMP_SUCCESS]
    assert wrap(t.robot.yaw - start) == pytest.approx(0.0, abs=0.06)
    assert any(abs(wrap(y - math.radians(-100.0))) < 0.06 for y in t.robot.yaw_history)


def test_negative_turn_angle_turns_the_other_way():
    t = started('direct', turn_angle=-math.pi / 2)
    t.robot.run(15.0)
    assert t.outcomes == [Outcome.EARLY_DUMP_SUCCESS]
    assert min(t.robot.yaw_history) == pytest.approx(-math.pi / 2, abs=0.06)


def test_arms_already_at_dumping_height_skip_raising():
    t = started('direct', robot_kwargs=dict(arms=0.5))
    t.robot.run(15.0)
    assert t.outcomes == [Outcome.EARLY_DUMP_SUCCESS]
    assert not any(c[0] or c[1] for c in t.io.arm_commands)


@pytest.mark.parametrize('mode', ['nav', 'direct'])
def test_missing_odometry_at_start_fails_without_moving(mode):
    t = started(mode, sense=False)
    t.robot.odometry_on = False
    t.robot.run(1.9)
    assert t.outcomes == []
    t.robot.run(0.2)
    assert t.outcomes == [Outcome.FAILED]
    assert t.io.pending_acquire is None and t.io.arm_commands == []


def test_odometry_arriving_soon_after_start_is_waited_for():
    t = started('direct', sense=False)
    t.robot.odometry_on = False
    t.robot.run(1.0)
    assert t.io.arm_commands == []
    t.robot.odometry_on = True
    t.robot.run(15.0)
    assert t.outcomes == [Outcome.EARLY_DUMP_SUCCESS]


def test_stale_odometry_at_start_is_not_used():
    io = FakeIO()
    state = BrunoEarlyDump('direct')
    io.run_setup([state])
    Robot(io).sense()
    io.advance(1.0)
    state.enter()
    outcomes = io.start(state, Dispatch())
    io.advance(2.1)
    assert outcomes == [Outcome.FAILED]
    assert io.pending_acquire is None


def test_missing_arm_feedback_fails_after_the_feedback_timeout():
    t = started('direct')
    t.robot.position_on = False
    t.io.subscriptions['position'][0][0].value = None
    t.robot.run(2.0)
    assert t.outcomes == [Outcome.FAILED]
    assert not any(c[0] or c[1] for c in t.io.arm_commands)
    assert t.io.releases == 1


def test_arms_that_do_not_rise_fail_after_the_arm_timeout():
    t = started('direct', robot_kwargs=dict(arm_rate=0.0), arm_timeout_sec=3.0)
    t.robot.run(2.5)
    assert t.outcomes == []
    t.robot.run(1.0)
    assert t.outcomes == [Outcome.FAILED]
    assert t.io.arm_commands[-1] == (0.0,) * 4


def test_lost_odometry_during_a_direct_turn_fails():
    t = started('direct')
    t.robot.run(1.6)  # Arms are up, turning has started.
    assert t.io.drive_commands and t.io.drive_commands[-1][1] > 0
    t.robot.odometry_on = False
    t.robot.run(1.0)
    assert t.outcomes == [Outcome.FAILED]
    assert t.io.drive_commands[-1] == (0.0, 0.0)


def test_refused_lease_fails():
    t = started('direct')
    t.robot.auto_grant = False
    t.io.deny(RuntimeError('A dispatched operation owns the outputs'))
    assert t.outcomes == [Outcome.FAILED]


def test_late_navigation_result_after_cancel_starts_nothing():
    t = started('nav')
    t.robot.run(2.0)
    t.state.cancel()
    t.dispatch.goals[0].answer('SUCCESS')
    assert t.io.pending_acquire is None
    assert drum_commands(t.io) == []
    assert t.outcomes == []


def test_front_drum_only():
    t = started('direct', drums='front')
    t.robot.run(15.0)
    assert set(drum_commands(t.io)) == {(0.0, 0.0, -1.0, 0.0)}


def test_state_is_reusable_across_cycles():
    t = started('direct')
    t.robot.run(15.0)
    assert t.outcomes == [Outcome.EARLY_DUMP_SUCCESS]
    t.robot.front = t.robot.back = 0.9
    t.robot.sense()
    t.state.enter()
    second = t.io.start(t.state, t.dispatch)
    t.robot.run(15.0)
    assert second == [Outcome.EARLY_DUMP_SUCCESS]


@pytest.mark.parametrize('kwargs', [
    dict(rotation_mode='spin'), dict(dump_time_sec=2.9), dict(dump_time_sec=5.1),
    dict(drums='middle'), dict(turn_angle=0.0), dict(turn_angle=math.pi),
    dict(arm_target=1.5), dict(arm_speed=0.0), dict(max_angular_speed=float('nan')),
    dict(min_angular_speed=1.0, max_angular_speed=0.5), dict(startup_timeout_sec=0.0),
])
def test_invalid_configuration_is_rejected(kwargs):
    kwargs.setdefault('rotation_mode', 'direct')
    with pytest.raises(ValueError):
        BrunoEarlyDump(**kwargs)


def test_rotation_mode_is_required():
    with pytest.raises(TypeError):
        BrunoEarlyDump()


# Test machines.

@pytest.mark.parametrize('name, cls, mode', [
    ('early_dump_test', EarlyDumpTestMachine, 'nav'),
    ('early_dump_test_direct', EarlyDumpDirectTestMachine, 'direct'),
])
def test_early_dump_machines_are_registered_and_configured(name, cls, mode):
    assert MACHINES[name] is cls
    berm = object()
    standoffs = []
    markers = SimpleNamespace(berm_goal=lambda standoff=0.0: standoffs.append(standoff) or berm)
    request = SimpleNamespace(time_limit_sec=60.0)
    assert cls.valid(request, markers)
    assert not cls.valid(request, None)
    assert not cls.valid(request, SimpleNamespace(berm_goal=lambda standoff=0.0: None))
    machine = cls.from_goal(request, markers)
    assert machine.states[BrunoEarlyDump].rotation_mode == mode
    assert machine.states[TraverseToCenterBerm].goal_provider() is berm
    assert set(standoffs) == {BERM_STANDOFF}


@pytest.mark.parametrize('cls', [EarlyDumpTestMachine, EarlyDumpDirectTestMachine])
def test_early_dump_machines_handle_every_declared_outcome(cls):
    for state in cls.state_types:
        if state is cls.end_state:
            continue
        for outcome in state.outcomes:
            assert (state, outcome) in cls.transitions
    assert cls.transitions[TraverseToCenterBerm, Outcome.BERM_REACHED] is BrunoEarlyDump
    assert cls.transitions[BrunoEarlyDump, Outcome.EARLY_DUMP_SUCCESS] is RunEnd
    assert cls.success_outcomes == {Outcome.EARLY_DUMP_SUCCESS}
