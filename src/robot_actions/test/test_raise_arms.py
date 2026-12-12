"""Arm targets, independent stopping, and RaiseArms failure paths."""

from types import SimpleNamespace

import pytest
from robot_action_interfaces.action import RaiseArms

from robot_actions.raise_arms import BrunoRaiseArms, DEFAULTS, RaiseArmsServer
from robot_actions.server import Command


@pytest.mark.parametrize('height, extension', [(0.4, 0.6), (1.0, 0.0)])
def test_raises_each_arm_to_the_extension_for_the_requested_height(height, extension):
    index = RaiseArms.Goal.BRUNO_INDEX
    server = SimpleNamespace(
        goal=SimpleNamespace(request=RaiseArms.Goal(index=index, height=height)),
        variants={index: BrunoRaiseArms},
    )
    routine = RaiseArmsServer.make_routine(server, index, DEFAULTS)
    assert routine.step(0.0, (extension, 0.8)) == ('raising', Command(back_arm=1.0), False)
    assert routine.step(0.1, (extension, extension)) == ('raising', Command(), True)


def test_fully_raised_arms_can_report_a_tiny_residual_extension():
    routine = BrunoRaiseArms(DEFAULTS, 0.0)
    assert routine.step(0.0, (9e-10, 1e-5)) == ('raising', Command(back_arm=1.0), False)
    assert routine.step(0.1, (9e-10, 9e-10)) == ('raising', Command(), True)


def test_missing_feedback_waits_at_zero_then_aborts():
    routine = BrunoRaiseArms(DEFAULTS, 0.6)
    assert routine.step(0.0, None) == ('waiting', Command(), False)
    with pytest.raises(RuntimeError, match='lost position'):
        routine.step(0.5, None)


def test_lost_feedback_after_motion_aborts():
    routine = BrunoRaiseArms(DEFAULTS, 0.6)
    routine.step(0.0, (0.8, 0.8))
    with pytest.raises(RuntimeError, match='lost position'):
        routine.step(0.1, None)


def test_arm_that_never_reaches_target_times_out():
    routine = BrunoRaiseArms(DEFAULTS, 0.6)
    routine.step(0.0, (0.8, 0.8))
    with pytest.raises(RuntimeError, match='did not reach'):
        routine.step(8.0, (0.8, 0.8))
