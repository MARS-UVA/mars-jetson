"""Return to the excavation approach with Bruno's orange end facing inward."""

from copy import deepcopy
import math

from robot_action_interfaces.msg import GoalTolerance

from .traverse_to_excavation import TraverseToExcavation


class BrunoTraverseToExcavation(TraverseToExcavation):
    tolerance = GoalTolerance(x=0.50, y=0.30, yaw=math.radians(30), require_heading=True)

    def __init__(self, excavation_goal):
        if not callable(excavation_goal):
            raise ValueError('An excavation goal provider is required')

        def orange_first_goal():
            target = excavation_goal()
            if target is None:
                return None
            goal = deepcopy(target)
            q = goal.pose.orientation
            # Multiply by a half-turn about local Z. base_link +X points toward blue.
            q.x, q.y, q.z, q.w = q.y, -q.x, q.w, -q.z
            return goal

        super().__init__(orange_first_goal)
