"""Turn in place using odometry feedback."""

import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from robot_action_interfaces.action import Spin


ODOM_TIMEOUT = 0.5
TURN_TIMEOUT = 15.0
TURN_SPEED = 0.4
STALL_WINDOW = 3.0
MIN_PROGRESS = math.radians(2.0)


class SpinServer(Node):
    def __init__(self):
        super().__init__('robot_spin')
        self.busy = False
        self.goal = None
        self.yaw = None
        self.odom_received = None
        odom_topic = self.declare_parameter('odom_topic', '/ground_truth/odom').value
        self.create_subscription(Odometry, odom_topic, self.on_odometry, qos_profile_sensor_data)
        self.velocity = self.create_publisher(Twist, 'cmd_vel/spin', 1)
        self.server = ActionServer(
            self, Spin, 'robot_spin', self.execute,
            goal_callback=self.on_goal, cancel_callback=self.on_cancel)
        self.create_timer(0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_odometry(self, message):
        q = message.pose.pose.orientation
        length = math.hypot(q.x, q.y, q.z, q.w)
        if not math.isfinite(length) or length == 0.0:
            return
        x, y, z, w = (value / length for value in (q.x, q.y, q.z, q.w))
        self.yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        self.odom_received = time.monotonic()

    def on_goal(self, request):
        if (self.busy or request.index not in (Spin.Goal.RELATIVE, Spin.Goal.ABSOLUTE)
                or not math.isfinite(request.angle)):
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def on_cancel(self, _goal):
        return CancelResponse.ACCEPT

    async def execute(self, goal):
        self.goal = goal
        self.result = Future(executor=self.executor)
        self.started = time.monotonic()
        self.previous_yaw = (
            self.yaw if self.odom_received is not None
            and self.started - self.odom_received <= ODOM_TIMEOUT else None)
        self.turned_angle = 0.0
        self.progress_time = self.started
        self.target_angle = None
        try:
            return await self.result
        finally:
            self.busy = False

    def tick(self):
        if self.goal is None:
            return
        if self.goal.is_cancel_requested:
            self.finish('CANCELED')
            return

        now = time.monotonic()
        if self.odom_received is None or now - self.odom_received > ODOM_TIMEOUT:
            if self.previous_yaw is not None or now - self.started >= ODOM_TIMEOUT:
                self.finish('ODOMETRY_LOST')
            return
        if self.target_angle is None:
            self.target_angle = self.goal.request.angle
            if self.goal.request.index == Spin.Goal.ABSOLUTE:
                delta = self.target_angle - self.yaw
                self.target_angle = math.atan2(math.sin(delta), math.cos(delta))
                self.previous_yaw = self.yaw
            self.progress_error = abs(self.target_angle)
        if self.previous_yaw is not None:
            delta = self.yaw - self.previous_yaw
            self.turned_angle += math.atan2(math.sin(delta), math.cos(delta))
        self.previous_yaw = self.yaw
        target = self.target_angle
        direction = math.copysign(1.0, target)
        remaining = direction * (target - self.turned_angle)
        self.goal.publish_feedback(Spin.Feedback(turned_angle=self.turned_angle))

        if remaining <= 0.0:
            self.finish('SUCCEEDED')
            return
        if now - self.started >= TURN_TIMEOUT:
            self.finish('TIMED_OUT')
            return
        if self.progress_error - remaining >= MIN_PROGRESS:
            self.progress_error = remaining
            self.progress_time = now
        elif now - self.progress_time >= STALL_WINDOW:
            self.finish('STALLED')
            return
        self.command_turn(direction)

    def command_turn(self, direction):
        command = Twist()
        command.angular.z = TURN_SPEED * direction
        self.velocity.publish(command)

    def finish(self, outcome):
        self.velocity.publish(Twist())
        self.get_logger().info(f'Spin {outcome}: measured {self.turned_angle:.3f} rad')
        success = outcome == 'SUCCEEDED'
        if success:
            self.goal.succeed()
        elif outcome == 'CANCELED':
            self.goal.canceled()
        else:
            self.goal.abort()
        self.goal = None
        self.result.set_result(Spin.Result(
            success=success, turned_angle=self.turned_angle, outcome=outcome))


def main(args=None):
    rclpy.init(args=args)
    node = SpinServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok() and node.goal is not None:
            node.velocity.publish(Twist())
        node.server.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
