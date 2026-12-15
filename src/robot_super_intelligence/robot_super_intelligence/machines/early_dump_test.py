"""Drive to the centre of the berm, then run BrunoEarlyDump in Gazebo."""

from .berm_machine import BermMachine
from ..outcomes import Outcome
from ..states import (
    BrunoEarlyDump, DisableBermObstacle, EnableBermObstacle, RunEnd,
    TraverseToCenterBerm, TraverseToConstruction,
)
from ..states.bruno_berm import berm_approach


class EarlyDumpTestMachine(BermMachine):
    state_types = (EnableBermObstacle, TraverseToConstruction, DisableBermObstacle,
                   TraverseToCenterBerm, BrunoEarlyDump, RunEnd)
    end_state = RunEnd
    success_outcomes = frozenset({Outcome.EARLY_DUMP_SUCCESS})
    transitions = {
        (EnableBermObstacle, Outcome.BERM_OBSTACLE_ENABLED): TraverseToConstruction,
        (EnableBermObstacle, Outcome.FAILED): RunEnd,
        (TraverseToConstruction, Outcome.CONSTRUCTION_REACHED): DisableBermObstacle,
        (DisableBermObstacle, Outcome.BERM_OBSTACLE_DISABLED): TraverseToCenterBerm,
        (DisableBermObstacle, Outcome.FAILED): RunEnd,
        **{(TraverseToConstruction, outcome): RunEnd
           for outcome in TraverseToConstruction.outcomes - {Outcome.CONSTRUCTION_REACHED}},
        (TraverseToCenterBerm, Outcome.BERM_REACHED): BrunoEarlyDump,
        **{(TraverseToCenterBerm, outcome): RunEnd
           for outcome in TraverseToCenterBerm.outcomes - {Outcome.BERM_REACHED}},
        **{(BrunoEarlyDump, outcome): RunEnd for outcome in BrunoEarlyDump.outcomes},
    }

    @classmethod
    def valid(cls, request, arena_markers=None):
        return berm_approach(arena_markers) is not None

    @classmethod
    def build_states(cls, request, arena_markers):
        staging, _, _, _ = berm_approach(arena_markers)
        return {
            TraverseToConstruction: TraverseToConstruction(lambda: staging),
            TraverseToCenterBerm: TraverseToCenterBerm(arena_markers.berm_goal),
            BrunoEarlyDump: BrunoEarlyDump(arena_markers.berm_goal),
            RunEnd: RunEnd(),
        }
