"""BrunoEarlyDump: dump sideways at the centre of the berm, then face the wall again.

Assumes Bruno is at the centre of the berm zone facing the wall, with full
drums, during one of the first few cycles of a run. In order, the state:

1. raises both arms to the dumping height, using actuator feedback;
2. rotates by ``turn_angle`` (+90 degrees by default);
3. spins the drums in the dump direction for ``dump_time_sec`` (3-5 s);
4. stops the drums;
5. rotates back to the configured berm heading.

All motion is dispatched through supervised actions.
"""

import math

from robot_action_interfaces.action import EmptyDrums, RaiseArms, Spin

from .state import State
from ..outcomes import Outcome


# Normalized actuator position for dumping; 1.0 is fully lowered and smaller
# values are higher. Placeholder until the dumping height is measured: this is
# the height BrunoDig already raises to.
DUMP_ARM_TARGET = 0.6

DRUMS = {'front': (True, False), 'back': (False, True), 'both': (True, True)}


class BrunoEarlyDump(State):
    outcomes = frozenset({Outcome.EARLY_DUMP_SUCCESS, Outcome.POSSIBLY_BEACHED, Outcome.FAILED})

    def __init__(self, berm_goal, *, arm_target=DUMP_ARM_TARGET, turn_angle=math.pi / 2,
                 drums='both', drum_speed=1.0, dump_time_sec=4.0):
        if drums not in DRUMS:
            raise ValueError(f'drums must be one of {tuple(DRUMS)}')
        if not 3.0 <= dump_time_sec <= 5.0:
            raise ValueError('dump_time_sec must be between 3 and 5 seconds')
        if not 0.0 < drum_speed <= 1.0:
            raise ValueError('drum_speed must be in (0, 1]')
        if not 0.0 <= arm_target <= 1.0:
            raise ValueError('arm_target must be a normalized position in [0, 1]')
        if not math.isfinite(turn_angle) or not 0 < abs(turn_angle) < math.pi:
            raise ValueError('turn_angle must be non-zero and less than a half turn')
        self.arm_target = arm_target
        self.turn_angle = turn_angle
        self.front_drum, self.back_drum = DRUMS[drums]
        self.drum_speed = drum_speed
        self.dump_time_sec = dump_time_sec
        self.berm_goal = berm_goal
        self.enter()

    def enter(self):
        self.on_complete = None
        self.dispatch = None
        self.finished = False

    def cancel(self):
        # The manager cancels the action. Ignore any late callback.
        self.finished = True

    # Sequence.

    def start(self, dispatch, on_complete):
        self.dispatch = dispatch
        self.on_complete = on_complete
        berm = self.berm_goal()
        if berm is None:
            self.finish(Outcome.FAILED)
            return
        q = berm.pose.orientation
        wall_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        frame = berm.header.frame_id
        self.steps = [
            self.raise_arms,
            lambda done: self.rotate(math.remainder(wall_yaw + self.turn_angle, math.tau), frame, done),
            self.empty_drums,
            lambda done: self.rotate(wall_yaw, frame, done),
        ]
        self.next_step()

    def next_step(self, outcome=None):
        if self.finished:
            return
        if outcome is not None:
            self.finish(outcome)
        elif not self.steps:
            self.finish(Outcome.EARLY_DUMP_SUCCESS)
        else:
            self.steps.pop(0)(self.next_step)

    def finish(self, outcome):
        if self.finished:
            return
        self.finished = True
        self.on_complete(outcome)

    # Steps.

    def raise_arms(self, done):
        goal = RaiseArms.Goal(index=RaiseArms.Goal.BRUNO_INDEX, target_position=self.arm_target)
        self.dispatch(goal, lambda outcome: done(None if outcome == 'SUCCESS' else Outcome.FAILED))

    def empty_drums(self, done):
        goal = EmptyDrums.Goal(
            index=EmptyDrums.Goal.BRUNO_INDEX, front_drum=self.front_drum, back_drum=self.back_drum,
            duration_sec=self.dump_time_sec, speed=self.drum_speed)
        self.dispatch(goal, lambda outcome: done(None if outcome == 'SUCCESS' else Outcome.FAILED))

    def rotate(self, angle, frame, done):
        def turned(outcome, result):
            if self.finished:
                return
            if outcome == 'SUCCESS':
                done()
                return

            reason = result.outcome if result is not None else outcome
            done(Outcome.POSSIBLY_BEACHED if reason in ('STALLED', 'TIMED_OUT') else Outcome.FAILED)

        self.dispatch(Spin.Goal(index=Spin.Goal.ABSOLUTE, angle=angle, frame_id=frame),
                      turned, include_result=True)
