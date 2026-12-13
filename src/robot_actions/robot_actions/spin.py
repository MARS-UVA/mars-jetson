"""Turn in place using odometry feedback."""

import math
import time

from geometry_msgs.msg import Pose, Quaternion, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from rclpy.time import Time
from robot_action_interfaces.action import Spin
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener


ODOM_TIMEOUT = 0.5
TURN_TIMEOUT = 15.0
STALL_WINDOW = 3.0
MIN_PROGRESS = math.radians(2.0)


def yaw_of(orientation):
    q = orientation
    length = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(length) or length == 0.0:
        return None
    x, y, z, w = (value / length for value in (q.x, q.y, q.z, q.w))
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class SpinServer(Node):
    def __init__(self):
        super().__init__('robot_spin')
        self.busy = False
        self.goal = None
        self.yaw = None
        self.odom_frame = ''
        self.odom_received = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        odom_topic = self.declare_parameter('odom_topic', '/ground_truth/odom').value
        self.declare_parameter('speed', 0.4)
        self.create_subscription(Odometry, odom_topic, self.on_odometry, qos_profile_sensor_data)
        self.velocity = self.create_publisher(Twist, 'cmd_vel/spin', 1)
        self.server = ActionServer(
            self, Spin, 'robot_spin', self.execute,
            goal_callback=self.on_goal, cancel_callback=self.on_cancel)
        self.create_timer(0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_odometry(self, message):
        yaw = yaw_of(message.pose.pose.orientation)
        if yaw is None:
            return
        self.yaw = yaw
        self.odom_frame = message.header.frame_id
        self.odom_received = time.monotonic()

    def absolute_yaw_in_odometry(self, request):
        if not request.frame_id or request.frame_id == self.odom_frame:
            return request.angle
        if not self.odom_frame:
            return None
        try:
            transform = self.tf_buffer.lookup_transform(self.odom_frame, request.frame_id, Time())
        except TransformException as error:
            self.get_logger().warning(f'Cannot transform Spin target: {error}')
            return None
        orientation = Quaternion(z=math.sin(request.angle / 2), w=math.cos(request.angle / 2))
        return yaw_of(do_transform_pose(Pose(orientation=orientation), transform).orientation)

    def on_goal(self, request):
        if (self.busy or request.index not in (Spin.Goal.RELATIVE, Spin.Goal.ABSOLUTE)
                or not math.isfinite(request.angle)):
            return GoalResponse.REJECT
        speed = self.get_parameter('speed').value
        if not math.isfinite(speed) or speed <= 0.0:
            self.get_logger().error('Spin speed must be positive and finite')
            return GoalResponse.REJECT
        self.turn_speed = speed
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
                yaw_goal = self.absolute_yaw_in_odometry(self.goal.request)
                if yaw_goal is None:
                    self.finish('FRAME_UNAVAILABLE')
                    return
                delta = yaw_goal - self.yaw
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
        command.angular.z = self.turn_speed * direction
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
