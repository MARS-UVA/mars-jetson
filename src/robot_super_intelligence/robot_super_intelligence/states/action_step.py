"""A mission step that delegates its work to one ROS action."""

from .state import State
from ..outcomes import Outcome


class ActionStep(State):
    def __init__(self, make_goal, success):
        self.make_goal = make_goal
        self.success = success
        self.outcomes = frozenset({success, Outcome.FAILED})

    def start(self, dispatch, on_complete):
        goal = self.make_goal()
        if goal is None:
            on_complete(Outcome.FAILED)
            return
        dispatch(goal, lambda result: on_complete(
            self.success if result == 'SUCCESS' else Outcome.FAILED))
