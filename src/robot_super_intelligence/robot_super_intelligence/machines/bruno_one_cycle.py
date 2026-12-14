"""Dig once, align at construction, dump, and return orange-end first."""

from autonomy_msgs.action import Dig

from ..machine import Machine
from ..states.bruno_berm import BrunoEnterBerm, BrunoExitBerm, berm_approach
from ..outcomes import Outcome
from ..states import (
    AlignToBerm, BrunoTraverseToExcavation, BrunoEarlyDump, Excavate, RunEnd,
    TraverseToConstruction,
)


class BrunoOneCycle(Machine):
    state_types = (Excavate, TraverseToConstruction, AlignToBerm, BrunoEnterBerm,
                   BrunoEarlyDump, BrunoExitBerm,
                   BrunoTraverseToExcavation, RunEnd)
    initial_state = Excavate
    end_state = RunEnd
    success_outcomes = frozenset({Outcome.EXCAVATION_REACHED})
    transitions = {
        (Excavate, Outcome.EXCAVATE_SUCCESS): TraverseToConstruction,
        (TraverseToConstruction, Outcome.CONSTRUCTION_REACHED): AlignToBerm,
        (AlignToBerm, Outcome.SPIN_SUCCESS): BrunoEnterBerm,
        (BrunoEnterBerm, Outcome.BERM_REACHED): BrunoEarlyDump,
        (BrunoEarlyDump, Outcome.EARLY_DUMP_SUCCESS): BrunoExitBerm,
        (BrunoExitBerm, Outcome.BERM_EXITED): BrunoTraverseToExcavation,
        (Excavate, Outcome.FAILED): RunEnd,
        (AlignToBerm, Outcome.FAILED): RunEnd,
        (BrunoEnterBerm, Outcome.FAILED): RunEnd,
        (BrunoEarlyDump, Outcome.FAILED): RunEnd,
        (BrunoEarlyDump, Outcome.POSSIBLY_BEACHED): RunEnd,
        (BrunoExitBerm, Outcome.FAILED): RunEnd,
        **{(TraverseToConstruction, outcome): RunEnd
           for outcome in TraverseToConstruction.outcomes - {Outcome.CONSTRUCTION_REACHED}},
        **{(BrunoTraverseToExcavation, outcome): RunEnd
           for outcome in BrunoTraverseToExcavation.outcomes},
    }

    @classmethod
    def valid(cls, request, arena_markers=None):
        return (request.routine_index == Dig.Goal.BRUNO_INDEX
                and berm_approach(arena_markers) is not None
                and arena_markers.excavation_goal() is not None)

    @classmethod
    def from_goal(cls, request, arena_markers=None):
        approach = berm_approach(arena_markers, TraverseToConstruction.tolerance.y)
        if approach is None:
            raise ValueError('Missing berm approach')
        staging, _, entry_limit, exit_limit = approach
        return cls(request.time_limit_sec, states={
            Excavate: Excavate(request.routine_index),
            TraverseToConstruction: TraverseToConstruction(lambda: staging),
            AlignToBerm: AlignToBerm(arena_markers.berm_goal),
            BrunoEnterBerm: BrunoEnterBerm(staging, entry_limit),
            BrunoEarlyDump: BrunoEarlyDump(arena_markers.berm_goal),
            BrunoExitBerm: BrunoExitBerm(staging, exit_limit),
            BrunoTraverseToExcavation: BrunoTraverseToExcavation(arena_markers.excavation_goal),
            RunEnd: RunEnd(),
        })

    def advance(self, outcome):
        previous = self.current
        super().advance(outcome)
        if previous is BrunoEarlyDump and outcome is Outcome.EARLY_DUMP_SUCCESS:
            self.completed_cycles += 1
