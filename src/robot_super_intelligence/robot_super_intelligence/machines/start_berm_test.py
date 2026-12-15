"""Test-only machine: start approach, center berm, beaching check."""

from .berm_machine import BermMachine
from ..outcomes import Outcome
from ..states import (
    DisableBermObstacle, EnableBermObstacle, IsBeached, RunEnd, TraverseToCenterBerm, TraverseToStart,
)


class StartBermTestMachine(BermMachine):
    state_types = (EnableBermObstacle, TraverseToStart, DisableBermObstacle,
                   TraverseToCenterBerm, IsBeached, RunEnd)
    end_state = RunEnd
    success_outcomes = frozenset({Outcome.NOT_BEACHED})
    transitions = {
        (EnableBermObstacle, Outcome.BERM_OBSTACLE_ENABLED): TraverseToStart,
        (EnableBermObstacle, Outcome.FAILED): RunEnd,
        (TraverseToStart, Outcome.START_REACHED): DisableBermObstacle,
        (DisableBermObstacle, Outcome.BERM_OBSTACLE_DISABLED): TraverseToCenterBerm,
        (DisableBermObstacle, Outcome.FAILED): RunEnd,
        (TraverseToCenterBerm, Outcome.BERM_REACHED): IsBeached,
        (IsBeached, Outcome.NOT_BEACHED): RunEnd,
        **{(TraverseToStart, outcome): RunEnd
           for outcome in TraverseToStart.outcomes - {Outcome.START_REACHED}},
        **{(TraverseToCenterBerm, outcome): RunEnd
           for outcome in TraverseToCenterBerm.outcomes - {Outcome.BERM_REACHED}},
    }

    @classmethod
    def valid(cls, request, arena_markers=None):
        return (arena_markers is not None
                and arena_markers.start_goal() is not None
                and arena_markers.berm_goal() is not None)

    @classmethod
    def build_states(cls, request, arena_markers):
        return {
            TraverseToStart: TraverseToStart(arena_markers.start_goal),
            TraverseToCenterBerm: TraverseToCenterBerm(arena_markers.berm_goal),
            IsBeached: IsBeached(),
            RunEnd: RunEnd(),
        }
