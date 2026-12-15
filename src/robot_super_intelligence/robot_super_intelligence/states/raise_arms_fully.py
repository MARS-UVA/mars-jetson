"""Raise Bruno's arms fully before construction traversal."""

from robot_action_interfaces.action import RaiseArms

from .action_step import ActionStep
from ..outcomes import Outcome


class RaiseArmsFully(ActionStep):
    def __init__(self):
        super().__init__(
            lambda: RaiseArms.Goal(index=RaiseArms.Goal.BRUNO_INDEX, height=1.0),
            Outcome.ARMS_FULLY_RAISED)
