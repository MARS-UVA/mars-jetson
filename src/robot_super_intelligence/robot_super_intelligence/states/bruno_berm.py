"""Shared berm staging and Y-controlled straight drives."""

import math
from copy import deepcopy

from robot_action_interfaces.action import DriveStraight

from ..outcomes import Outcome
from .action_step import ActionStep


# Distances in meters from the NASA arena wall at Y = 0.
STAGING_Y = 2.40
# Padded corner radius hypot(0.86, 0.40) + 16 cm wall gap + 1 cm stop tolerance.
# ENTRY_Y = 1.12
# Padded corner 4 cm wall gap.
ENTRY_Y = 0.90
EXIT_MARGIN = 0.25


def berm_approach(arena_markers, staging_y_tolerance=0.0):
    if arena_markers is None:
        return None
    construction = arena_markers.construction_goal()
    berm = arena_markers.berm_goal()
    if construction is None or berm is None or construction.header.frame_id != berm.header.frame_id:
        return None

    q = berm.pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    x, y = math.cos(yaw), math.sin(yaw)
    if abs(y) < 1e-6:
        return None
    # Intersect the berm centerline with the staging Y, clear of the keepout.
    center = berm.pose.position
    distance = (center.y - STAGING_Y) / y
    entry_distance = (ENTRY_Y - STAGING_Y) / y
    if not math.isfinite(distance) or not 0.0 < entry_distance <= distance:
        return None

    staging = deepcopy(construction)
    staging.pose.position.x = center.x - distance * x
    staging.pose.position.y = STAGING_Y
    staging.pose.orientation = berm.pose.orientation
    # Allow the full staging error along the drive heading, plus 5 cm.
    entry_limit = entry_distance + staging_y_tolerance / abs(y) + 0.05
    return staging, berm, entry_limit, entry_distance + EXIT_MARGIN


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
