"""Common keepout lifecycle for missions that intentionally enter the berm."""

from ..machine import Machine
from ..outcomes import Outcome
from ..states import DisableBermObstacle, EnableBermObstacle


class BermMachine(Machine):
    initial_state = EnableBermObstacle
    restore_berm = False

    @classmethod
    def from_goal(cls, request, arena_markers=None, *, berm_obstacle_client):
        states = cls.build_states(request, arena_markers)
        states[EnableBermObstacle] = EnableBermObstacle(berm_obstacle_client)
        states[DisableBermObstacle] = DisableBermObstacle(berm_obstacle_client)
        return cls(request.time_limit_sec, states=states)

    def advance(self, outcome):
        super().advance(outcome)
        # Track the need for cleanup before sending the disable request. Even
        # a canceled service call can have changed the mask on the server.
        if self.current is DisableBermObstacle:
            self.restore_berm = True
        elif outcome is Outcome.BERM_OBSTACLE_ENABLED:
            self.restore_berm = False
