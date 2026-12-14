"""Navigate to the configured construction destination."""

from robot_action_interfaces.msg import GoalTolerance

from .traverse import Traverse
from ..outcomes import Outcome


class TraverseToConstruction(Traverse):
    tolerance = GoalTolerance(x=0.15, y=0.50, require_heading=False)
    # Direct entry or dumping has no separate alignment step.
    aligned_tolerance = GoalTolerance(x=0.15, y=0.20, yaw=0.20, require_heading=True)
    success_outcome = Outcome.CONSTRUCTION_REACHED
    outcomes = frozenset({success_outcome, Outcome.FAILED}) | Traverse.failure_outcomes

    def __init__(self, construction_goal, *, require_heading=False):
        super().__init__(construction_goal)
        if require_heading:
            self.tolerance = self.aligned_tolerance
