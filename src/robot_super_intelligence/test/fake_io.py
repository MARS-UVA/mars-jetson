"""A ROS-free StateIO stand-in for unit-testing states.

    io = FakeIO()
    state = MyState()
    io.run_setup([state])
    outcomes = io.start(state)           # start() like MachineRunner does
    io.feed('position', Position(...))   # deliver a message
    io.grant()                           # answer the pending acquire_outputs()
    io.advance(0.5)                      # move time forward and fire timers
    assert io.arm_commands[-1] == (0.0, 0.0, -1.0, 0.0)
    assert outcomes == [Outcome.EARLY_DUMP_SUCCESS]
"""

import math
from unittest.mock import Mock

from robot_super_intelligence.state_io import MOTOR_TOPIC_PREFIXES


class FakeLatest:
    def __init__(self, io):
        self._io = io
        self._received = None
        self.value = None

    def age(self):
        if self._received is None:
            return math.inf
        return self._io.now() - self._received


class FakeTimer:
    def __init__(self, period, callback, start):
        self.period = period
        self.callback = callback
        self.next = start + period
        self.canceled = False

    def cancel(self):
        self.canceled = True


class FakePublisher:
    def __init__(self, io, topic):
        self._io = io
        self.topic = topic

    def publish(self, message):
        self._io.published.setdefault(self.topic, []).append(message)


class FakeLease:
    def __init__(self, io):
        self._io = io

    @property
    def active(self):
        return self._io._lease is self

    def arm(self, front_arm=0.0, back_arm=0.0, front_drum=0.0, back_drum=0.0):
        if not self.active:
            return False
        self._io.arm_commands.append((front_arm, back_arm, front_drum, back_drum))
        return True

    def drive(self, linear=0.0, angular=0.0):
        if not self.active:
            return False
        self._io.drive_commands.append((linear, angular))
        return True

    def release(self, on_released=None):
        if self.active:
            self._io._lease = None
            self._io.releases += 1
        if on_released is not None:
            on_released()


class FakeIO:
    def __init__(self):
        self.time = 0.0
        self.logger = Mock()
        self.subscriptions = {}
        self.published = {}
        self.timers = []
        self.arm_commands = []
        self.drive_commands = []
        self.releases = 0
        self.pending_acquire = None
        self._lease = None
        self._setting_up = False
        self._scope_open = False

    # StateIO interface.

    def run_setup(self, states):
        self._setting_up = True
        try:
            for state in {id(state): state for state in states}.values():
                setup = getattr(state, 'setup', None)
                if setup is not None:
                    setup(self)
        finally:
            self._setting_up = False

    def subscribe(self, msg_type, topic, callback=None, qos=10):
        assert self._setting_up, 'subscribe() is only available inside setup(io)'
        latest = FakeLatest(self)
        self.subscriptions.setdefault(topic, []).append((latest, callback))
        return latest

    def publisher(self, msg_type, topic, qos=10):
        assert self._setting_up, 'publisher() is only available inside setup(io)'
        name = topic.strip('/')
        if any(name == prefix or name.startswith(prefix + '/')
               for prefix in MOTOR_TOPIC_PREFIXES):
            raise ValueError(f'{topic} reaches the robot outputs; use acquire_outputs()')
        return FakePublisher(self, topic)

    def now(self):
        return self.time

    def timer(self, period_sec, callback):
        assert self._scope_open, 'timer() is only available while a state is running'
        timer = FakeTimer(period_sec, callback, self.time)
        self.timers.append(timer)
        return timer

    @property
    def lease_busy(self):
        return self._lease is not None or self.pending_acquire is not None

    def acquire_outputs(self, on_ready):
        assert self._scope_open, 'acquire_outputs() is only available while a state is running'
        if self.lease_busy:
            on_ready(None, RuntimeError('The outputs are already leased'))
            return
        self.pending_acquire = on_ready

    def begin_scope(self):
        self._scope_open = True

    def end_scope(self, then):
        self.revoke()
        then()

    def revoke(self):
        self._scope_open = False
        for timer in self.timers:
            timer.cancel()
        self.timers.clear()
        if self._lease is not None:
            self._lease = None
            self.releases += 1
        self.pending_acquire = None

    # Test controls.

    def start(self, state, dispatch=None):
        """Start state as MachineRunner would; returns the list its outcomes go to.

        Like the runner, only the first completion counts, and it ends the
        state's scope (stopping timers and releasing the lease).
        """
        outcomes = []

        def on_complete(outcome):
            if not outcomes:
                outcomes.append(outcome)
                self.end_scope(lambda: None)

        self.begin_scope()
        state.start(dispatch, on_complete)
        return outcomes

    def feed(self, topic, message):
        """Deliver a message to every subscription on topic."""
        for latest, callback in self.subscriptions.get(topic, []):
            latest.value = message
            latest._received = self.time
            if callback is not None:
                callback(message)

    def grant(self):
        """Grant the pending acquire_outputs() request and return the lease."""
        on_ready, self.pending_acquire = self.pending_acquire, None
        assert on_ready is not None, 'No acquire_outputs() request is pending'
        self._lease = FakeLease(self)
        on_ready(self._lease, None)
        return self._lease

    def deny(self, error=None):
        """Fail the pending acquire_outputs() request."""
        on_ready, self.pending_acquire = self.pending_acquire, None
        assert on_ready is not None, 'No acquire_outputs() request is pending'
        on_ready(None, error or RuntimeError('denied'))

    def advance(self, seconds):
        """Move time forward, firing due timers in order."""
        end = self.time + seconds
        while True:
            due = [timer for timer in self.timers if not timer.canceled and timer.next <= end]
            if not due:
                break
            timer = min(due, key=lambda t: t.next)
            self.time = timer.next
            timer.next += timer.period
            timer.callback()
        self.time = end
