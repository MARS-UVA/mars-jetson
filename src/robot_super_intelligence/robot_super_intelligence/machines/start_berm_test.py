"""Test-only machine: start approach, center berm, beaching check."""

from ..machine import Machine
from ..outcomes import Outcome
from ..states import IsBeached, RunEnd, TraverseToCenterBerm, TraverseToStart

class StartBermTestMachine(Machine):
    state_types = (TraverseToStart, TraverseToCenterBerm, IsBeached, RunEnd)
    initial_state = TraverseToStart
    end_state = RunEnd
    success_outcomes = frozenset({Outcome.NOT_BEACHED})
    transitions = {
        (TraverseToStart, Outcome.START_REACHED): TraverseToCenterBerm,
        (TraverseToCenterBerm, Outcome.BERM_REACHED): IsBeached,
        (IsBeached, Outcome.NOT_BEACHED): RunEnd,
        (TraverseToStart, Outcome.FAILED): RunEnd,
        (TraverseToCenterBerm, Outcome.FAILED): RunEnd,
    }

    @classmethod
    def valid(cls, request, arena_markers=None):
        return (arena_markers is not None
                and arena_markers.start_goal() is not None
                and arena_markers.berm_goal() is not None)

    @classmethod
    def from_goal(cls, request, arena_markers=None):
        return cls(request.time_limit_sec, states={
            TraverseToStart: TraverseToStart(arena_markers.start_goal),
            TraverseToCenterBerm: TraverseToCenterBerm(arena_markers.berm_goal),
            IsBeached: IsBeached(),
            RunEnd: RunEnd(),
        })
