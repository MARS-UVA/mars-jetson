"""ROS action adapters supervised by the manager, independent of machine states."""


import math

from action_msgs.msg import GoalStatus
from autonomy_msgs.action import Dig, Dump
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from rclpy.action import ActionClient
from robot_control_msgs.msg import RobotState

from .outcomes import Outcome


class Operation:
    def result_outcome(self, response):
        succeeded = (response.status == GoalStatus.STATUS_SUCCEEDED
                     and getattr(response.result, 'success', True))
        return 'SUCCESS' if succeeded else 'CHILD_FAILED'


class NavigationOperation(Operation):
    source = 'navigation'
    mode = RobotState.NAVIGATION

    def __init__(self, node):
        self.client = ActionClient(node, NavigateToPose, 'navigate_to_pose') if node else None

    def valid(self, request):
        pose = request.target_pose
        p, q = pose.pose.position, pose.pose.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        return (bool(pose.header.frame_id) and all(math.isfinite(v) for v in values)
                and abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.0) < 1e-3)

    def send_goal(self, request, feedback, on_response):
        future = self.client.send_goal_async(
            NavigateToPose.Goal(pose=request.target_pose), feedback_callback=feedback)
        future.add_done_callback(on_response)

    def result_outcome(self, response):
        if super().result_outcome(response) == 'SUCCESS':
            return 'SUCCESS'
        code = getattr(response.result, 'error_code', None)
        if code in (ComputePathToPose.Result.NO_VALID_PATH, FollowPath.Result.NO_VALID_CONTROL):
            return Outcome.PLANNING_FAILED.value
        if code == FollowPath.Result.FAILED_TO_MAKE_PROGRESS:
            return Outcome.POSSIBLY_BEACHED.value
        return Outcome.NAVIGATION_IMPOSSIBLE.value


class DigOperation(Operation):
    source = 'dig'
    mode = RobotState.DIG

    def __init__(self, node):
        self.client = ActionClient(node, Dig, 'dig') if node else None

    def valid(self, request):
        return request.routine_index in (
            Dig.Goal.BRUNO_INDEX, Dig.Goal.FRONTLOADER_INDEX, Dig.Goal.GROUND_DRUM_INDEX)

    def send_goal(self, request, feedback, on_response):
        future = self.client.send_goal_async(
            Dig.Goal(index=request.routine_index), feedback_callback=feedback)
        future.add_done_callback(on_response)


class DumpOperation(Operation):
    source = 'dump'
    mode = RobotState.DUMP

    def __init__(self, node):
        self.client = ActionClient(node, Dump, 'dump') if node else None

    def valid(self, request):
        return request.routine_index in (
            Dump.Goal.BRUNO_INDEX, Dump.Goal.FRONTLOADER_INDEX, Dump.Goal.GROUND_DRUM_INDEX)

    def send_goal(self, request, feedback, on_response):
        future = self.client.send_goal_async(
            Dump.Goal(index=request.routine_index), feedback_callback=feedback)
        future.add_done_callback(on_response)
