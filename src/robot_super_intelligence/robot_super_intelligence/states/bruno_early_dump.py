"""BrunoEarlyDump: dump sideways at the centre of the berm, then face the wall again.

Assumes Bruno is at the centre of the berm zone facing the wall, with full
drums, during one of the first few cycles of a run. In order, the state:

1. raises both arms to the dumping height, using actuator feedback;
2. rotates by ``turn_angle`` (+90 degrees by default);
3. spins the drums in the dump direction for ``dump_time_sec`` (3-5 s);
4. stops the drums;
5. rotates back to the heading it started with.

The state leases the arm and drum outputs between supervised Spin actions.
"""

import math

from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from robot_action_interfaces.action import Spin
from serial_msgs.msg import Position

from .state import State
from ..outcomes import Outcome


# Normalized actuator position for dumping; 1.0 is fully lowered and smaller
# values are higher. Placeholder until the dumping height is measured: this is
# the height BrunoDig already raises to.
DUMP_ARM_TARGET = 0.6

DRUMS = {'front': (1.0, 0.0), 'back': (0.0, 1.0), 'both': (1.0, 1.0)}


class BrunoEarlyDump(State):
    outcomes = frozenset({Outcome.EARLY_DUMP_SUCCESS, Outcome.POSSIBLY_BEACHED, Outcome.FAILED})

    def __init__(self, *,
                 arm_target=DUMP_ARM_TARGET, arm_speed=1.0, arm_timeout_sec=8.0,
                 turn_angle=math.pi / 2, drums='both', drum_speed=1.0, dump_time_sec=4.0,
                 odom_topic='spin/odom', position_topic='position', feedback_timeout_sec=0.5,
                 control_period_sec=0.1, startup_timeout_sec=2.0):
        if drums not in DRUMS:
            raise ValueError(f'drums must be one of {tuple(DRUMS)}')
        if not 3.0 <= dump_time_sec <= 5.0:
            raise ValueError('dump_time_sec must be between 3 and 5 seconds')
        positive = dict(arm_speed=arm_speed, arm_timeout_sec=arm_timeout_sec,
                        drum_speed=drum_speed, feedback_timeout_sec=feedback_timeout_sec,
                        control_period_sec=control_period_sec,
                        startup_timeout_sec=startup_timeout_sec)
        for name, value in positive.items():
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be positive and finite')
        if not 0.0 <= arm_target <= 1.0:
            raise ValueError('arm_target must be a normalized position in [0, 1]')
        if not math.isfinite(turn_angle) or not 0 < abs(turn_angle) < math.pi:
            raise ValueError('turn_angle must be non-zero and less than a half turn')
        self.arm_target = arm_target
        self.arm_speed = arm_speed
        self.arm_timeout_sec = arm_timeout_sec
        self.turn_angle = turn_angle
        self.front_drum, self.back_drum = DRUMS[drums]
        self.drum_speed = drum_speed
        self.dump_time_sec = dump_time_sec
        self.odom_topic = odom_topic
        self.position_topic = position_topic
        self.feedback_timeout_sec = feedback_timeout_sec
        self.control_period_sec = control_period_sec
        self.startup_timeout_sec = startup_timeout_sec
        self.enter()

    def setup(self, io):
        self.io = io
        self.odom = io.subscribe(Odometry, self.odom_topic, qos=qos_profile_sensor_data)
        self.position = io.subscribe(Position, self.position_topic)

    def enter(self):
        self.on_complete = None
        self.dispatch = None
        self.lease = None
        self.loop = None
        self.start_yaw = None
        self.finished = False

    def cancel(self):
        # The manager revokes the lease and cancels any Spin goal; this
        # only stops late callbacks from starting the next step.
        self.finished = True

    # Sequence.

    def start(self, dispatch, on_complete):
        self.dispatch = dispatch
        self.on_complete = on_complete
        waiting_since = self.io.now()

        # Subscriptions start with the run, so odometry may not have arrived yet.
        def check_odometry():
            odom = self.fresh(self.odom)
            if odom is not None and odom.header.frame_id:
                self.stop_loop()
                self.begin()
            elif self.io.now() - waiting_since >= self.startup_timeout_sec:
                self.stop_loop()
                self.io.logger.error('BrunoEarlyDump needs current odometry to start')
                self.finish(Outcome.FAILED)

        self.run_loop(check_odometry)

    def begin(self):
        self.steps = [
            self.raise_arms,
            self.turn_sideways,
            self.spin_drums,
            lambda done: self.rotate(self.start_yaw, done),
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
        self.stop_loop()
        lease, self.lease = self.lease, None
        if lease is not None and lease.active:
            lease.release(lambda: self.on_complete(outcome))
        else:
            self.on_complete(outcome)

    # Steps.

    def raise_arms(self, done):
        def work(lease):
            started = self.io.now()

            def tick():
                position = self.fresh(self.position)
                elapsed = self.io.now() - started
                if position is None:
                    lease.arm()
                    if elapsed > self.feedback_timeout_sec:
                        self.io.logger.error('BrunoEarlyDump has no arm position feedback')
                        self.end_loop(done, Outcome.FAILED)
                    return
                front = position.front_actuator_position
                back = position.back_actuator_position
                if max(front, back) <= self.arm_target:
                    lease.arm()
                    self.end_loop(done)
                elif elapsed > self.arm_timeout_sec:
                    lease.arm()
                    self.io.logger.error('BrunoEarlyDump arms did not reach the dumping height')
                    self.end_loop(done, Outcome.FAILED)
                else:
                    lease.arm(front_arm=self.arm_speed if front > self.arm_target else 0.0,
                              back_arm=self.arm_speed if back > self.arm_target else 0.0)
                    lease.drive()

            self.run_loop(tick)

        self.with_lease(work, done)

    def spin_drums(self, done):
        def work(lease):
            started = self.io.now()

            def tick():
                if self.io.now() - started >= self.dump_time_sec:
                    lease.arm()  # End drum rotation.
                    self.end_loop(done)
                else:
                    # Negative drum speed dumps, as in the Dump action's routines.
                    lease.arm(front_drum=-self.drum_speed * self.front_drum,
                              back_drum=-self.drum_speed * self.back_drum)
                    lease.drive()

            self.run_loop(tick)

        self.with_lease(work, done)

    def turn_sideways(self, done):
        odom = self.fresh(self.odom)
        if odom is None or not odom.header.frame_id:
            self.io.logger.error('BrunoEarlyDump needs current odometry before turning')
            done(Outcome.FAILED)
            return
        q = odom.pose.pose.orientation
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if not math.isfinite(norm) or norm == 0.0:
            self.io.logger.error('BrunoEarlyDump received an invalid odometry orientation')
            done(Outcome.FAILED)
            return
        x, y, z, w = (value / norm for value in (q.x, q.y, q.z, q.w))
        self.start_yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        self.rotate(math.remainder(self.start_yaw + self.turn_angle, math.tau), done)

    def rotate(self, angle, done):
        def turned(outcome, result):
            if self.finished:
                return
            if outcome == 'SUCCESS':
                done()
                return

            reason = result.outcome if result is not None else outcome
            self.io.logger.warn(f'BrunoEarlyDump rotation failed: {reason}')
            done(Outcome.POSSIBLY_BEACHED if reason in ('STALLED', 'TIMED_OUT') else Outcome.FAILED)

        self.without_lease(lambda: self.dispatch(
            Spin.Goal(index=Spin.Goal.ABSOLUTE, angle=angle), turned, include_result=True))

    # Helpers.

    def fresh(self, latest):
        return latest.value if latest.age() <= self.feedback_timeout_sec else None

    def with_lease(self, work, done):
        if self.lease is not None and self.lease.active:
            work(self.lease)
            return

        def ready(lease, error):
            if self.finished:
                return
            if error is not None:
                self.io.logger.error(f'BrunoEarlyDump cannot lease the outputs: {error}')
                done(Outcome.FAILED)
                return
            self.lease = lease
            work(lease)

        self.io.acquire_outputs(ready)

    def without_lease(self, then):
        lease, self.lease = self.lease, None
        if lease is not None and lease.active:
            lease.release(lambda: None if self.finished else then())
        else:
            then()

    def run_loop(self, tick):
        self.loop = self.io.timer(self.control_period_sec, tick)
        tick()

    def stop_loop(self):
        if self.loop is not None:
            self.loop.cancel()
            self.loop = None

    def end_loop(self, done, outcome=None):
        self.stop_loop()
        done(outcome)
