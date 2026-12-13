"""Shared berm staging and Y-controlled straight drives."""

import math
from copy import deepcopy

from robot_action_interfaces.action import DriveStraight

from ..outcomes import Outcome
from .action_step import ActionStep


ENTRY_Y = 0.90  # meters from the NASA arena wall at Y = 0
TRAVEL_MARGIN = 0.25  # Nav2 can finish 0.20 m short of staging.


def berm_approach(arena_markers):
    if arena_markers is None:
        return None
    construction = arena_markers.construction_goal()
    berm = arena_markers.berm_goal()
    if construction is None or berm is None or construction.header.frame_id != berm.header.frame_id:
        return None

    q = berm.pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    x, y = math.cos(yaw), math.sin(yaw)
    center = berm.pose.position
    approach = construction.pose.position
    distance = (center.x - approach.x) * x + (center.y - approach.y) * y
    if not math.isfinite(distance) or distance <= 0.0:
        return None

    # Use the construction approach depth on the line through the berm center.
    staging = deepcopy(construction)
    staging.pose.position.x = center.x - distance * x
    staging.pose.position.y = center.y - distance * y
    staging.pose.orientation = berm.pose.orientation
    if abs(y) < 1e-6:
        return None
    entry_distance = (ENTRY_Y - staging.pose.position.y) / y
    if not 0.0 < entry_distance <= distance:
        return None
    return staging, berm, entry_distance + TRAVEL_MARGIN


class BrunoEnterBerm(ActionStep):
    def __init__(self, staging, limit):
        super().__init__(
            lambda: DriveStraight.Goal(distance=limit, target_y_frame=staging.header.frame_id,
                                       target_y=ENTRY_Y), Outcome.BERM_REACHED)


class BrunoExitBerm(ActionStep):
    def __init__(self, staging, limit):
        super().__init__(
            lambda: DriveStraight.Goal(distance=-limit, target_y_frame=staging.header.frame_id,
                                       target_y=staging.pose.position.y), Outcome.BERM_EXITED)
