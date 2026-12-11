"""Stage at the berm, drive in, dump, and reverse back to staging."""

import math
from copy import deepcopy

from robot_action_interfaces.action import DriveStraight

from ..machine import Machine
from ..outcomes import Outcome
from ..states import BrunoEarlyDump, RunEnd, TraverseToConstruction
from ..states.action_step import ActionStep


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


class BermEntryTestMachine(Machine):
    initial_state = 'TraverseToBermStaging'
    end_state = 'RunEnd'
    success_outcomes = frozenset({Outcome.BERM_EXITED})
    transitions = {
        ('TraverseToBermStaging', Outcome.CONSTRUCTION_REACHED): 'BrunoEnterBerm',
        **{('TraverseToBermStaging', outcome): 'RunEnd'
           for outcome in TraverseToConstruction.outcomes - {Outcome.CONSTRUCTION_REACHED}},
        ('BrunoEnterBerm', Outcome.BERM_REACHED): 'BrunoEarlyDump',
        ('BrunoEnterBerm', Outcome.FAILED): 'RunEnd',
        ('BrunoEarlyDump', Outcome.EARLY_DUMP_SUCCESS): 'BrunoExitBerm',
        **{('BrunoEarlyDump', outcome): 'RunEnd'
           for outcome in BrunoEarlyDump.outcomes - {Outcome.EARLY_DUMP_SUCCESS}},
        ('BrunoExitBerm', Outcome.BERM_EXITED): 'RunEnd',
        ('BrunoExitBerm', Outcome.FAILED): 'RunEnd',
    }

    @classmethod
    def valid(cls, request, arena_markers=None):
        return berm_approach(arena_markers) is not None

    @classmethod
    def from_goal(cls, request, arena_markers=None):
        approach = berm_approach(arena_markers)
        if approach is None:
            raise ValueError('Berm entry requires valid construction and berm markers')
        staging, berm, limit = approach
        frame = staging.header.frame_id
        return cls(request.time_limit_sec, states={
            'TraverseToBermStaging': TraverseToConstruction(lambda: staging),
            'BrunoEnterBerm': ActionStep(
                lambda: DriveStraight.Goal(distance=limit, target_y_frame=frame, target_y=ENTRY_Y),
                Outcome.BERM_REACHED),
            'BrunoEarlyDump': BrunoEarlyDump(lambda: berm),
            'BrunoExitBerm': ActionStep(
                lambda: DriveStraight.Goal(distance=-limit, target_y_frame=frame,
                                           target_y=staging.pose.position.y),
                Outcome.BERM_EXITED),
            'RunEnd': RunEnd(),
        })
