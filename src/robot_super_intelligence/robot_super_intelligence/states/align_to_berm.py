"""Turn in place to face the construction wall before dumping."""

import math

from robot_action_interfaces.action import Spin

from .action_step import ActionStep
from ..outcomes import Outcome


class AlignToBerm(ActionStep):
    def __init__(self, berm_goal):
        if not callable(berm_goal):
            raise ValueError('A berm goal provider is required')

        def spin_goal():
            berm = berm_goal()
            if berm is None:
                return None
            q = berm.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return Spin.Goal(index=Spin.Goal.ABSOLUTE, angle=yaw, frame_id=berm.header.frame_id)

        super().__init__(spin_goal, Outcome.SPIN_SUCCESS)
