"""Drive straight for a signed distance or to a Y coordinate within that limit."""

import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from rclpy.time import Time
from robot_action_interfaces.action import DriveStraight
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener

from .server import run
from .spin import ODOM_TIMEOUT, yaw_of


Y_TOLERANCE = 0.01  # meters


class DriveStraightServer(Node):
    def __init__(self):
        super().__init__('drive_straight')
        self.busy = False
        self.goal = None
        self.odom_received = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.declare_parameter('speed', 0.2)
        odom_topic = self.declare_parameter('odom_topic', '/ground_truth/odom').value
        self.create_subscription(Odometry, odom_topic, self.on_odometry, qos_profile_sensor_data)
        self.velocity = self.create_publisher(Twist, 'cmd_vel/drive_straight', 1)
        self.server = ActionServer(
            self, DriveStraight, 'drive_straight', self.execute,
            goal_callback=self.on_goal, cancel_callback=self.on_cancel)
        self.create_timer(0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_odometry(self, message):
        pose = message.pose.pose
        yaw = yaw_of(pose.orientation)
        if yaw is None or not all(math.isfinite(v) for v in (pose.position.x, pose.position.y)):
            return
        self.odom_pose = pose
        self.odom_stamp = message.header.stamp
        self.position = (pose.position.x, pose.position.y)
        self.yaw = yaw
        self.frame = (message.header.frame_id, message.child_frame_id)
        self.odom_received = time.monotonic()

    def on_goal(self, request):
        if self.busy or not math.isfinite(request.distance):
            return GoalResponse.REJECT
        if request.target_y_frame and (
                request.distance == 0.0 or not math.isfinite(request.target_y)):
            return GoalResponse.REJECT
        speed = self.get_parameter('speed').value
        if not math.isfinite(speed) or speed <= 0.0:
            self.get_logger().error('DriveStraight speed must be positive and finite')
            return GoalResponse.REJECT
        # Give the base time to get moving and finish even when it slips.
        self.timeout = 2.0 * abs(request.distance) / speed + 3.0
        if not math.isfinite(self.timeout):
            return GoalResponse.REJECT
        self.velocity_command = math.copysign(speed, request.distance)
        self.busy = True
        return GoalResponse.ACCEPT

    def on_cancel(self, _goal):
        return CancelResponse.ACCEPT

    def pose_in_frame(self, frame):
        if frame == self.frame[0]:
            return self.odom_pose
        try:
            transform = self.tf_buffer.lookup_transform(frame, self.frame[0], Time())
        except TransformException as error:
            self.get_logger().warning(f'Cannot resolve drive target frame: {error}')
            return None
        # The latest map correction can lag odometry. A zero stamp denotes a static TF.
        stamp = Time.from_msg(transform.header.stamp)
        if stamp.nanoseconds:
            age = Time.from_msg(self.odom_stamp) - stamp
            if abs(age.nanoseconds) * 1e-9 > ODOM_TIMEOUT:
                return None
        return do_transform_pose(self.odom_pose, transform)

    async def execute(self, goal):
        self.goal = goal
        self.result = Future(executor=self.executor)
        self.accepted_at = time.monotonic()
        self.start_position = None
        self.traveled = 0.0
        try:
            return await self.result
        finally:
            self.busy = False

    def tick(self):
        if self.goal is None:
            return
        if self.goal.is_cancel_requested:
            self.finish('canceled')
            return
        request = self.goal.request
        distance = request.distance
        if distance == 0.0:
            self.finish('succeeded')
            return

        now = time.monotonic()
        if self.odom_received is None or now - self.odom_received > ODOM_TIMEOUT:
            if self.start_position is not None or now - self.accepted_at >= ODOM_TIMEOUT:
                self.finish('odometry_lost')
            return

        drive_time = self.get_clock().now()
        if self.start_position is None:
            self.start_position = self.position
            self.heading = (math.cos(self.yaw), math.sin(self.yaw))
            self.start_frame = self.frame
            self.started = drive_time
        if self.frame != self.start_frame or drive_time < self.started:
            self.finish('odometry_lost')
            return

        dx = self.position[0] - self.start_position[0]
        dy = self.position[1] - self.start_position[1]
        self.traveled = dx * self.heading[0] + dy * self.heading[1]
        self.goal.publish_feedback(DriveStraight.Feedback(traveled_distance=self.traveled))
        speed = self.velocity_command
        if request.target_y_frame:
            pose = self.pose_in_frame(request.target_y_frame)
            yaw = yaw_of(pose.orientation) if pose is not None else None
            if yaw is None or not math.isfinite(pose.position.y):
                self.finish('frame_unavailable')
                return
            error = request.target_y - pose.position.y
            if abs(error) <= Y_TOLERANCE:
                self.finish('succeeded')
                return
            # A straight drive cannot turn to recover a missed target.
            heading_y = math.sin(yaw)
            if abs(heading_y) < 1e-6 or error * speed * heading_y <= 0.0:
                self.finish('target_unreachable')
                return
            # Slow down over the last 10 cm at the default 0.2 m/s.
            speed = math.copysign(min(abs(speed), 2.0 * abs(error)), speed)

        if math.copysign(1.0, distance) * (distance - self.traveled) <= 0.0:
            self.finish('distance_limit' if request.target_y_frame else 'succeeded')
        elif (drive_time - self.started).nanoseconds * 1e-9 >= self.timeout:
            self.finish('timed_out')
        else:
            command = Twist()
            command.linear.x = speed
            self.velocity.publish(command)

    def finish(self, outcome):
        self.velocity.publish(Twist())
        status = outcome.upper()
        self.get_logger().info(f'DriveStraight {status}: measured {self.traveled:.3f} m')
        success = outcome == 'succeeded'
        if success:
            self.goal.succeed()
        elif outcome == 'canceled':
            self.goal.canceled()
        else:
            self.goal.abort()
        self.goal = None
        self.result.set_result(DriveStraight.Result(
            success=success, traveled_distance=self.traveled, outcome=status))

    def destroy_node(self):
        self.server.destroy()
        return super().destroy_node()


def main(args=None):
    run(DriveStraightServer, args)
