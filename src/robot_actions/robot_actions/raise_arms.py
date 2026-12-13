"""Raise Bruno's arms to a requested position using actuator feedback."""

import math
import time

from rclpy.action import GoalResponse
from rclpy.qos import qos_profile_sensor_data
from robot_action_interfaces.action import RaiseArms
from serial_msgs.msg import Position

from .server import Command, RoutineServer, run


DEFAULTS = {'arm_speed': 1.0, 'arm_timeout_sec': 8.0, 'feedback_timeout_sec': 0.5}
EXTENSION_TOLERANCE = 1e-6


class BrunoRaiseArms:
    def __init__(self, parameters, target_extension):
        if any(not math.isfinite(value) or value <= 0 for value in parameters.values()):
            raise ValueError('Arm speed and timeouts must be positive and finite')
        self.parameters = parameters
        self.target_extension = target_extension
        self.started = None
        self.saw_position = False

    def step(self, now, positions):
        if self.started is None:
            self.started = now
        elapsed = now - self.started
        if positions is None:
            if self.saw_position or elapsed >= self.parameters['feedback_timeout_sec']:
                raise RuntimeError('RaiseArms lost position feedback')
            return 'waiting', Command(), False

        self.saw_position = True
        front, back = positions
        stop_extension = self.target_extension + EXTENSION_TOLERANCE
        if max(front, back) <= stop_extension:
            return 'raising', Command(), True
        if elapsed >= self.parameters['arm_timeout_sec']:
            raise RuntimeError('Arms did not reach the target in time')
        speed = self.parameters['arm_speed']
        return 'raising', Command(
            front_arm=speed if front > stop_extension else 0.0,
            back_arm=speed if back > stop_extension else 0.0,
        ), False


class RaiseArmsServer(RoutineServer):
    def __init__(self):
        super().__init__('raise_arms', RaiseArms, DEFAULTS, {RaiseArms.Goal.BRUNO_INDEX: BrunoRaiseArms})
        self.latest_position = None
        self.create_subscription(Position, 'position', self.on_position, qos_profile_sensor_data)

    def now(self):
        return time.monotonic()

    def on_goal(self, request):
        if not 0.0 <= request.height <= 1.0:
            return GoalResponse.REJECT
        return super().on_goal(request)

    def make_routine(self, index, parameters):
        target_extension = 1.0 - self.goal.request.height
        return self.variants[index](parameters, target_extension)

    def on_position(self, message):
        positions = (message.front_actuator_position, message.back_actuator_position)
        self.latest_position = (self.now(), positions) if all(0.0 <= p <= 1.0 for p in positions) else None

    def positions(self):
        if self.latest_position is not None:
            received, positions = self.latest_position
            if self.now() - received <= self.routine.parameters['feedback_timeout_sec']:
                return positions
        return None

    def publish_feedback(self, _phase, positions):
        if positions is not None:
            front, back = positions
            self.goal.publish_feedback(RaiseArms.Feedback(front_position=front, back_position=back))


def main(args=None):
    run(RaiseArmsServer, args)
