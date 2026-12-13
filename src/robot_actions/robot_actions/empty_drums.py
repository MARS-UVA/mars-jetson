"""Empty the selected Bruno drums while the rover stays stationary."""

import math
import time

from rclpy.action import GoalResponse
from robot_action_interfaces.action import EmptyDrums

from .server import Command, RoutineServer, run


class BrunoEmptyDrums:
    def __init__(self, goal):
        self.duration = goal.duration_sec
        self.command = Command(
            front_drum=-goal.speed if goal.front_drum else 0.0,
            back_drum=-goal.speed if goal.back_drum else 0.0,
        )
        self.started = None

    def step(self, now, _positions):
        if self.started is None:
            self.started = now
        if now - self.started >= self.duration:
            return 'emptying', Command(), True
        return 'emptying', self.command, False


class EmptyDrumsServer(RoutineServer):
    def __init__(self):
        super().__init__('empty_drums', EmptyDrums, {},
                         {EmptyDrums.Goal.BRUNO_INDEX: BrunoEmptyDrums})

    def now(self):
        return time.monotonic()

    def on_goal(self, request):
        if (not (request.front_drum or request.back_drum)
                or not math.isfinite(request.duration_sec) or request.duration_sec <= 0.0
                or not 0.0 < request.speed <= 1.0):
            return GoalResponse.REJECT
        return super().on_goal(request)

    def make_routine(self, index, _parameters):
        return self.variants[index](self.goal.request)


def main(args=None):
    run(EmptyDrumsServer, args)
