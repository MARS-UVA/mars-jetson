"""Dig, traverse, dump, and return to the excavation approach once."""

from autonomy_msgs.action import Dig, Dump
from nav2_msgs.action import NavigateToPose

from ..machine import Machine
from ..operations import DigOperation, DumpOperation
from ..outcomes import Outcome
from ..states import RunEnd
from ..states.action_step import ActionStep


class OneCycleMachine(Machine):
    uses_state_io = False
    initial_state = 'Excavate'
    end_state = 'RunEnd'
    success_outcomes = frozenset({Outcome.EXCAVATION_REACHED})
    transitions = {
        ('Excavate', Outcome.EXCAVATE_SUCCESS): 'TraverseToConstruction',
        ('TraverseToConstruction', Outcome.CONSTRUCTION_REACHED): 'DumpMaterial',
        ('DumpMaterial', Outcome.DUMP_SUCCESS): 'TraverseToExcavation',
        ('TraverseToExcavation', Outcome.EXCAVATION_REACHED): 'RunEnd',
        ('Excavate', Outcome.FAILED): 'RunEnd',
        ('TraverseToConstruction', Outcome.FAILED): 'RunEnd',
        ('DumpMaterial', Outcome.FAILED): 'RunEnd',
        ('TraverseToExcavation', Outcome.FAILED): 'RunEnd',
    }

    @classmethod
    def valid(cls, request, arena_markers=None):
        return (DigOperation(None).valid_request(request) and DumpOperation(None).valid_request(request)
                and arena_markers is not None and arena_markers.construction_goal() is not None
                and arena_markers.excavation_goal() is not None)

    @classmethod
    def from_goal(cls, request, arena_markers=None):
        def navigate_to(goal_provider):
            target = goal_provider()
            if target is not None:
                return NavigateToPose.Goal(pose=target)

        return cls(request.time_limit_sec, states={
            'Excavate': ActionStep(lambda: Dig.Goal(index=request.routine_index),
                                   Outcome.EXCAVATE_SUCCESS),
            'TraverseToConstruction': ActionStep(
                lambda: navigate_to(arena_markers.construction_goal), Outcome.CONSTRUCTION_REACHED),
            'DumpMaterial': ActionStep(lambda: Dump.Goal(index=request.routine_index),
                                       Outcome.DUMP_SUCCESS),
            'TraverseToExcavation': ActionStep(
                lambda: navigate_to(arena_markers.excavation_goal), Outcome.EXCAVATION_REACHED),
            'RunEnd': RunEnd(),
        })

    def advance(self, outcome):
        previous = self.current
        super().advance(outcome)
        if previous == 'DumpMaterial' and outcome is Outcome.DUMP_SUCCESS:
            self.completed_cycles += 1
