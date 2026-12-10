"""Arm feedback, independent stopping, and RaisingArms failure paths."""

import pytest

from robot_actions.raise_arms import BrunoRaiseArms, DEFAULTS
from robot_actions.server import Command


def test_raises_only_the_arm_above_target_and_stops_when_both_reach_it():
    routine = BrunoRaiseArms(DEFAULTS, 0.6)
    assert routine.step(0.0, (0.55, 0.8)) == ('raising', Command(back_arm=1.0), False)
    assert routine.step(0.1, (0.55, 0.6)) == ('raising', Command(), True)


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
