#!/usr/bin/env python3
"""Supervise a Nav2 pose goal with per-request arrival tolerances."""

import math

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from robot_action_interfaces.action import NavigateToRegion
from tf2_ros import Buffer, TransformException, TransformListener


def valid_goal(request):
    target = request.target_pose
    p, q = target.pose.position, target.pose.orientation
    t = request.tolerance
    return (bool(target.header.frame_id.strip())
            and all(math.isfinite(v) for v in (p.x, p.y, p.z))
            and abs(math.hypot(q.x, q.y, q.z, q.w) - 1.0) < 1e-3
            and all(math.isfinite(v) and v >= 0 for v in (t.x, t.y))
            and (not t.require_heading or (math.isfinite(t.yaw) and t.yaw >= 0)))


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def in_region(request, current):
    target = request.target_pose.pose
    t = request.tolerance
    return (abs(current.position.x - target.position.x) <= t.x
            and abs(current.position.y - target.position.y) <= t.y
            and (not t.require_heading or abs(math.remainder(
                yaw(current.orientation) - yaw(target.orientation), math.tau)) <= t.yaw))


class NavigateToRegionServer(Node):
    def __init__(self):
        super().__init__('navigate_to_region')
        self.base_frame = self.declare_parameter('robot_base_frame', 'base_link').value
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.navigator = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.busy = False
        self.server = ActionServer(
            self, NavigateToRegion, 'navigate_to_region', self.execute,
            goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT)

    def on_goal(self, request):
        if self.busy or not valid_goal(request):
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def current_pose(self, frame):
        try:
            tf = self.buffer.lookup_transform(frame, self.base_frame, Time())
        except TransformException as error:
            self.get_logger().warning(f'Cannot locate robot in {frame}: {error}')
            return None
        stamp = Time.from_msg(tf.header.stamp)
        # A zero stamp denotes a static transform.
        if stamp.nanoseconds and abs((self.get_clock().now() - stamp).nanoseconds) > 500_000_000:
            return None
        pose = PoseStamped(header=tf.header)
        p = tf.transform.translation
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = p.x, p.y, p.z
        pose.pose.orientation = tf.transform.rotation
        return pose

    def check_region(self, goal):
        pose = self.current_pose(goal.request.target_pose.header.frame_id)
        if pose is None:
            return 'FRAME_UNAVAILABLE'
        goal.publish_feedback(NavigateToRegion.Feedback(current_pose=pose))
        return 'SUCCEEDED' if in_region(goal.request, pose.pose) else None

    async def execute(self, goal):
        try:
            outcome = await self.navigate(goal)
            if goal.is_cancel_requested:
                goal.canceled()
                outcome = 'CANCELED'
            elif outcome == 'SUCCEEDED':
                goal.succeed()
            else:
                goal.abort()
            return NavigateToRegion.Result(success=outcome == 'SUCCEEDED', outcome=outcome)
        finally:
            self.busy = False

    async def navigate(self, goal):
        if goal.is_cancel_requested:
            return 'CANCELED'
        initial = self.check_region(goal)
        if initial:
            return initial
        if not self.navigator.server_is_ready():
            return 'SERVER_UNAVAILABLE'

        child = await self.navigator.send_goal_async(
            NavigateToPose.Goal(pose=goal.request.target_pose))
        if not child.accepted:
            return 'GOAL_REJECTED'

        result = child.get_result_async()
        stop_reason = None

        def monitor():
            nonlocal stop_reason
            if stop_reason or result.done():
                return
            stop_reason = 'CANCELED' if goal.is_cancel_requested else self.check_region(goal)
            if stop_reason:
                # A cancellation acknowledgement alone does not mean Nav2 has stopped.
                child.cancel_goal_async()

        timer = self.create_timer(0.05, monitor, clock=Clock(clock_type=ClockType.STEADY_TIME))
        try:
            monitor()  # Cancellation may have arrived during goal acceptance.
            response = await result
        finally:
            self.destroy_timer(timer)

        if stop_reason in ('FRAME_UNAVAILABLE', 'CANCELED'):
            return stop_reason
        if response.status == GoalStatus.STATUS_SUCCEEDED or (
                response.status == GoalStatus.STATUS_CANCELED and stop_reason == 'SUCCEEDED'):
            # Nav2 may have stopped at its own tolerance or drifted out during cancellation.
            return self.check_region(goal) or 'OUTSIDE_REGION'
        self.get_logger().warning(f'Nav2 ended with error {response.result.error_code}')
        return {
            ComputePathToPose.Result.NO_VALID_PATH: 'NO_VALID_PATH',
            FollowPath.Result.NO_VALID_CONTROL: 'NO_VALID_CONTROL',
            FollowPath.Result.FAILED_TO_MAKE_PROGRESS: 'FAILED_TO_MAKE_PROGRESS',
        }.get(response.result.error_code, 'NAVIGATION_FAILED')


def main(args=None):
    rclpy.init(args=args)
    node = NavigateToRegionServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
