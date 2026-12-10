"""Drive to the centre of the berm, then run BrunoEarlyDump in Gazebo."""

from ..machine import Machine
from ..outcomes import Outcome
from ..states import BrunoEarlyDump, RunEnd, TraverseToCenterBerm, TraverseToConstruction


class EarlyDumpTestMachine(Machine):
    state_types = (TraverseToConstruction, TraverseToCenterBerm, BrunoEarlyDump, RunEnd)
    initial_state = TraverseToConstruction
    end_state = RunEnd
    success_outcomes = frozenset({Outcome.EARLY_DUMP_SUCCESS})
    transitions = {
        (TraverseToConstruction, Outcome.CONSTRUCTION_REACHED): TraverseToCenterBerm,
        **{(TraverseToConstruction, outcome): RunEnd
           for outcome in TraverseToConstruction.outcomes - {Outcome.CONSTRUCTION_REACHED}},
        (TraverseToCenterBerm, Outcome.BERM_REACHED): BrunoEarlyDump,
        **{(TraverseToCenterBerm, outcome): RunEnd
           for outcome in TraverseToCenterBerm.outcomes - {Outcome.BERM_REACHED}},
        **{(BrunoEarlyDump, outcome): RunEnd for outcome in BrunoEarlyDump.outcomes},
    }

    @classmethod
    def valid(cls, request, arena_markers=None):
        return (arena_markers is not None and arena_markers.construction_goal() is not None
                and arena_markers.berm_goal() is not None)

    @classmethod
    def from_goal(cls, request, arena_markers=None):
        return cls(request.time_limit_sec, states={
            TraverseToConstruction: TraverseToConstruction(arena_markers.construction_goal),
            TraverseToCenterBerm: TraverseToCenterBerm(arena_markers.berm_goal),
            BrunoEarlyDump: BrunoEarlyDump(arena_markers.berm_goal),
            RunEnd: RunEnd(),
        })
