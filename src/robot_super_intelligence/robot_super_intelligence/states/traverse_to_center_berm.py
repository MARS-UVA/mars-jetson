"""Navigate to the center of the berm zone with the berm approach heading."""

from .traverse import Traverse
from ..outcomes import Outcome


class TraverseToCenterBerm(Traverse):
    success_outcome = Outcome.BERM_REACHED
    outcomes = frozenset({success_outcome, Outcome.FAILED}) | Traverse.failure_outcomes

    def __init__(self, berm_goal):
        super().__init__(berm_goal)
