"""Selected drums run for the requested duration with no drive or arm motion."""

import pytest
from robot_action_interfaces.action import EmptyDrums

from robot_actions.empty_drums import BrunoEmptyDrums
from robot_actions.server import Command


@pytest.mark.parametrize('front, back, expected', [
    (True, False, Command(front_drum=-0.7)),
    (False, True, Command(back_drum=-0.7)),
    (True, True, Command(front_drum=-0.7, back_drum=-0.7)),
])
def test_selected_drums_stop_at_deadline(front, back, expected):
    routine = BrunoEmptyDrums(EmptyDrums.Goal(
        front_drum=front, back_drum=back, duration_sec=4.0, speed=0.7))
    assert routine.step(30.0, None) == ('emptying', expected, False)
    assert routine.step(33.9, None) == ('emptying', expected, False)
    assert routine.step(34.0, None) == ('emptying', Command(), True)
