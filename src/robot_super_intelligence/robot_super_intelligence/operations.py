"""ROS action adapters supervised by the manager, independent of machine states."""


import math

from action_msgs.msg import GoalStatus
from autonomy_msgs.action import Dig, Dump
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from rclpy.action import ActionClient
from robot_action_interfaces.action import DriveStraight, EmptyDrums, NavigateToRegion, RaiseArms, Spin
from robot_control_msgs.msg import RobotState

from .outcomes import Outcome


class Operation:
    def valid_request(self, request):
        return self.valid(self.goal_from_request(request))

    def send_goal(self, goal, feedback, on_response):
        future = self.client.send_goal_async(goal, feedback_callback=feedback)
        future.add_done_callback(on_response)

    def result_outcome(self, response):
        succeeded = (response.status == GoalStatus.STATUS_SUCCEEDED
                     and getattr(response.result, 'success', True))
        return 'SUCCESS' if succeeded else 'CHILD_FAILED'


def valid_pose(pose):
    p, q = pose.pose.position, pose.pose.orientation
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
    return (bool(pose.header.frame_id.strip()) and all(math.isfinite(v) for v in values)
            and abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.0) < 1e-3)


class NavigationOperation(Operation):
    goal_type = NavigateToPose.Goal
    source = 'navigation'
    mode = RobotState.NAVIGATION

    def __init__(self, node):
        self.client = ActionClient(node, NavigateToPose, 'navigate_to_pose') if node else None

    def goal_from_request(self, request):
        return NavigateToPose.Goal(pose=request.target_pose)

    def valid(self, goal):
        return valid_pose(goal.pose)

    def result_outcome(self, response):
        if super().result_outcome(response) == 'SUCCESS':
            return 'SUCCESS'
        code = getattr(response.result, 'error_code', None)
        if code in (ComputePathToPose.Result.NO_VALID_PATH, FollowPath.Result.NO_VALID_CONTROL):
            return Outcome.PLANNING_FAILED.value
        if code == FollowPath.Result.FAILED_TO_MAKE_PROGRESS:
            return Outcome.POSSIBLY_BEACHED.value
        return Outcome.NAVIGATION_IMPOSSIBLE.value


class RegionNavigationOperation(Operation):
    goal_type = NavigateToRegion.Goal
    source = 'navigation'

    def __init__(self, node):
        self.client = ActionClient(node, NavigateToRegion, 'navigate_to_region') if node else None

    def valid(self, goal):
        t = goal.tolerance
        limits = (t.x, t.y, t.yaw) if t.require_heading else (t.x, t.y)
        return valid_pose(goal.target_pose) and all(math.isfinite(v) and v >= 0 for v in limits)

    def result_outcome(self, response):
        if super().result_outcome(response) == 'SUCCESS':
            return 'SUCCESS'
        if response.result.outcome in ('NO_VALID_PATH', 'NO_VALID_CONTROL'):
            return Outcome.PLANNING_FAILED.value
        if response.result.outcome == 'FAILED_TO_MAKE_PROGRESS':
            return Outcome.POSSIBLY_BEACHED.value
        return Outcome.NAVIGATION_IMPOSSIBLE.value


class DigOperation(Operation):
    goal_type = Dig.Goal
    source = 'dig'
    mode = RobotState.DIG

    def __init__(self, node):
        self.client = ActionClient(node, Dig, 'dig') if node else None

    def goal_from_request(self, request):
        return Dig.Goal(index=request.routine_index)

    def valid(self, goal):
        return goal.index in (
            Dig.Goal.BRUNO_INDEX, Dig.Goal.FRONTLOADER_INDEX, Dig.Goal.GROUND_DRUM_INDEX)


class DumpOperation(Operation):
    goal_type = Dump.Goal
    source = 'dump'
    mode = RobotState.DUMP

    def __init__(self, node):
        self.client = ActionClient(node, Dump, 'dump') if node else None

    def goal_from_request(self, request):
        return Dump.Goal(index=request.routine_index)

    def valid(self, goal):
        return goal.index in (
            Dump.Goal.BRUNO_INDEX, Dump.Goal.FRONTLOADER_INDEX, Dump.Goal.GROUND_DRUM_INDEX)


class SpinOperation(Operation):
    goal_type = Spin.Goal
    source = 'spin'

    def __init__(self, node):
        self.client = ActionClient(node, Spin, 'robot_spin')

    def valid(self, goal):
        return math.isfinite(goal.angle)


class DriveStraightOperation(Operation):
    goal_type = DriveStraight.Goal
    source = 'drive_straight'

    def __init__(self, node):
        self.client = ActionClient(node, DriveStraight, 'drive_straight')

    def valid(self, goal):
        return math.isfinite(goal.distance) and (
            not goal.target_y_frame or (goal.distance != 0.0 and math.isfinite(goal.target_y)))


class RaiseArmsOperation(Operation):
    goal_type = RaiseArms.Goal
    source = 'raise_arms'

    def __init__(self, node):
        self.client = ActionClient(node, RaiseArms, 'raise_arms')

    def valid(self, goal):
        return goal.index == RaiseArms.Goal.BRUNO_INDEX and 0.0 <= goal.height <= 1.0


class EmptyDrumsOperation(Operation):
    goal_type = EmptyDrums.Goal
    source = 'empty_drums'

    def __init__(self, node):
        self.client = ActionClient(node, EmptyDrums, 'empty_drums')

    def valid(self, goal):
        return (goal.index == EmptyDrums.Goal.BRUNO_INDEX and (goal.front_drum or goal.back_drum)
                and math.isfinite(goal.duration_sec) and goal.duration_sec > 0.0
                and 0.0 < goal.speed <= 1.0)
