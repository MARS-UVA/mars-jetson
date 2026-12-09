"""IsBeached state: transition check, currently always not beached."""

from .state import State
from ..outcomes import Outcome


class BrunoExcavationFull(State):
    # Boilerplate until storage detection exists: always report DRUMS_FULL.
    outcomes = frozenset({Outcome.DRUMS_FULL})

    def start(self, dispatch, on_complete):
        on_complete(Outcome.DRUMS_FULL)
