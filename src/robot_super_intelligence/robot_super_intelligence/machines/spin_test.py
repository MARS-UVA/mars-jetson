"""One supervised 90-degree turn for Gazebo verification."""

import math

from robot_action_interfaces.action import Spin

from ..machine import Machine
from ..outcomes import Outcome
from ..states import RunEnd
from ..states.action_step import ActionStep


class SpinTestMachine(Machine):
    angle = math.pi / 2
    uses_state_io = False
    initial_state = 'Spin'
    end_state = 'RunEnd'
    success_outcomes = frozenset({Outcome.SPIN_SUCCESS})
    transitions = {
        ('Spin', Outcome.SPIN_SUCCESS): 'RunEnd',
        ('Spin', Outcome.FAILED): 'RunEnd',
    }

    @classmethod
    def from_goal(cls, request, arena_markers=None):
        return cls(request.time_limit_sec, states={
            'Spin': ActionStep(lambda: Spin.Goal(angle=cls.angle), Outcome.SPIN_SUCCESS),
            'RunEnd': RunEnd(),
        })


class SpinTestClockwiseMachine(SpinTestMachine):
    angle = -math.pi / 2
