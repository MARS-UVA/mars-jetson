"""Drive to the centre of the berm, then run BrunoEarlyDump in Gazebo."""

from ..machine import Machine
from ..outcomes import Outcome
from ..states import BrunoEarlyDump, RunEnd, TraverseToCenterBerm
from .start_berm_test import BERM_STANDOFF


class EarlyDumpTestMachine(Machine):
    state_types = (TraverseToCenterBerm, BrunoEarlyDump, RunEnd)
    initial_state = TraverseToCenterBerm
    end_state = RunEnd
    success_outcomes = frozenset({Outcome.EARLY_DUMP_SUCCESS})
    transitions = {
        (TraverseToCenterBerm, Outcome.BERM_REACHED): BrunoEarlyDump,
        **{(TraverseToCenterBerm, outcome): RunEnd
           for outcome in TraverseToCenterBerm.outcomes - {Outcome.BERM_REACHED}},
        **{(BrunoEarlyDump, outcome): RunEnd for outcome in BrunoEarlyDump.outcomes},
    }

    @classmethod
    def valid(cls, request, arena_markers=None):
        return arena_markers is not None and arena_markers.berm_goal(BERM_STANDOFF) is not None

    @classmethod
    def from_goal(cls, request, arena_markers=None):
        return cls(request.time_limit_sec, states={
            TraverseToCenterBerm: TraverseToCenterBerm(
                lambda: arena_markers.berm_goal(BERM_STANDOFF)),
            BrunoEarlyDump: BrunoEarlyDump(),
            RunEnd: RunEnd(),
        })
