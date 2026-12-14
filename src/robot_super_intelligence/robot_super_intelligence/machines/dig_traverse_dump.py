"""One dig, construction traversal, and dump, then finish."""

from autonomy_msgs.action import Dig, Dump

from ..machine import Machine
from ..operations import DigOperation, DumpOperation
from ..outcomes import Outcome
from ..states import RunEnd, TraverseToConstruction
from ..states.action_step import ActionStep


class DigTraverseDumpMachine(Machine):
    initial_state = 'Excavate'
    end_state = 'RunEnd'
    success_outcomes = frozenset({Outcome.DUMP_SUCCESS})
    transitions = {
        ('Excavate', Outcome.EXCAVATE_SUCCESS): 'TraverseToConstruction',
        ('TraverseToConstruction', Outcome.CONSTRUCTION_REACHED): 'DumpMaterial',
        ('DumpMaterial', Outcome.DUMP_SUCCESS): 'RunEnd',
        ('Excavate', Outcome.FAILED): 'RunEnd',
        ('TraverseToConstruction', Outcome.FAILED): 'RunEnd',
        ('DumpMaterial', Outcome.FAILED): 'RunEnd',
    }

    @classmethod
    def valid(cls, request, arena_markers=None):
        return (DigOperation(None).valid_request(request) and DumpOperation(None).valid_request(request)
                and arena_markers is not None and arena_markers.construction_goal() is not None)

    @classmethod
    def from_goal(cls, request, arena_markers=None):
        construction = TraverseToConstruction(arena_markers.construction_goal, require_heading=True)

        return cls(request.time_limit_sec, states={
            'Excavate': ActionStep(lambda: Dig.Goal(index=request.routine_index),
                                   Outcome.EXCAVATE_SUCCESS),
            'TraverseToConstruction': ActionStep(construction.make_goal, Outcome.CONSTRUCTION_REACHED),
            'DumpMaterial': ActionStep(lambda: Dump.Goal(index=request.routine_index),
                                       Outcome.DUMP_SUCCESS),
            'RunEnd': RunEnd(),
        })

    def advance(self, outcome):
        previous = self.current
        super().advance(outcome)
        if previous == 'DumpMaterial' and outcome is Outcome.DUMP_SUCCESS:
            self.completed_cycles += 1
