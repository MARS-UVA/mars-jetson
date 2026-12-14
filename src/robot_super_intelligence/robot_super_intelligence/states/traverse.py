"""Base class for machine states that navigate to a supplied destination."""

from abc import abstractmethod
from copy import deepcopy

from robot_action_interfaces.action import NavigateToRegion
from robot_action_interfaces.msg import GoalTolerance

from .state import State
from ..outcomes import Outcome


class Traverse(State):
    tolerance = GoalTolerance(x=0.20, y=0.20, yaw=0.20, require_heading=True)
    failure_outcomes = frozenset({
        Outcome.PLANNING_FAILED, Outcome.NAVIGATION_IMPOSSIBLE, Outcome.POSSIBLY_BEACHED,
    })

    def __init__(self, goal_provider):
        if not callable(goal_provider):
            raise ValueError('A destination provider is required')
        self.goal_provider = goal_provider

    @property
    @abstractmethod
    def success_outcome(self):
        """Outcome reported when the destination is reached."""

    def make_goal(self):
        target = self.goal_provider()
        if target is None:
            return None
        return NavigateToRegion.Goal(target_pose=target, tolerance=deepcopy(self.tolerance))

    def start(self, dispatch, on_complete):
        goal = self.make_goal()
        if goal is None:
            on_complete(Outcome.FAILED)
            return
        dispatch(goal, lambda outcome: on_complete(self.navigation_outcome(outcome)))

    def navigation_outcome(self, outcome):
        if outcome == 'SUCCESS':
            return self.success_outcome
        if outcome in self.failure_outcomes:
            return Outcome(outcome)
        return Outcome.NAVIGATION_IMPOSSIBLE
