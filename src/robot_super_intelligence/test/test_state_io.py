"""StateIO scoping, motor-topic refusal, and output lease ownership without a ROS graph."""

import math
from unittest.mock import Mock

import pytest
from geometry_msgs.msg import Twist
from std_msgs.msg import String

from robot_super_intelligence.state_io import StateIO

from fake_io import FakeIO


class Time:
    def __init__(self, nanoseconds):
        self.nanoseconds = nanoseconds

    def __sub__(self, other):
        return Time(self.nanoseconds - other.nanoseconds)


class Clock:
    def __init__(self):
        self.seconds = 0.0

    def now(self):
        return Time(int(round(self.seconds * 1e9)))


class Timer:
    def __init__(self, period, callback):
        self.period = period
        self.callback = callback
        self.canceled = False

    def cancel(self):
        self.canceled = True


class Publisher:
    def __init__(self, topic=''):
        self.topic = topic
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class Node:
    def __init__(self):
        self.subscriptions = {}
        self.publishers = {}
        self.timers = []
        self.destroyed = []
        self.logger = Mock()

    def get_namespace(self):
        return '/robot'

    def get_logger(self):
        return self.logger

    def create_subscription(self, msg_type, topic, callback, qos):
        self.subscriptions[topic] = callback
        return ('subscription', topic)

    def destroy_subscription(self, subscription):
        self.destroyed.append(subscription)

    def create_publisher(self, msg_type, topic, qos):
        self.publishers[topic] = Publisher(topic)
        return self.publishers[topic]

    def destroy_publisher(self, publisher):
        self.destroyed.append(('publisher', publisher.topic))

    def create_timer(self, period, callback, clock=None):
        timer = Timer(period, callback)
        self.timers.append(timer)
        return timer

    def destroy_timer(self, timer):
        self.destroyed.append(timer)

    def fire(self, timer=None):
        for candidate in list(self.timers):
            if (timer is None or candidate is timer) and not candidate.canceled:
                candidate.callback()


class Control:
    def __init__(self):
        self.steady_clock = Clock()
        self.state_arm_pub = Publisher('arm_drum_control/state')
        self.state_velocity_pub = Publisher('cmd_vel/state')
        self.state_command_timeout_sec = 0.5
        self.selects = []

    def motor_topics(self):
        return frozenset({'control/locks/stop', 'cmd_vel/stop', 'arm_drum_control/stop',
                          'cmd_vel/state', 'arm_drum_control/state'})

    def select(self, source, on_complete):
        self.selects.append((source, on_complete))

    def answer(self, error=None):
        source, on_complete = self.selects.pop(0)
        on_complete(error)
        return source


class Harness:
    def __init__(self):
        self.node = Node()
        self.control = Control()
        self.child_busy = False
        self.stopping = False
        self.idle = Mock()
        self.errors = []
        self.io = StateIO(self.node, self.control,
                          child_busy=lambda: self.child_busy,
                          is_stopping=lambda: self.stopping,
                          on_idle=self.idle, on_error=self.errors.append)

    def arm_messages(self):
        return [list(m.data) for m in self.control.state_arm_pub.messages]

    def leased(self):
        """Begin a scope and hold a granted lease."""
        self.io.begin_scope()
        ready = Mock()
        self.io.acquire_outputs(ready)
        assert self.control.answer() == 'state'
        lease, error = ready.call_args.args
        assert error is None and lease.active
        return lease


@pytest.fixture
def h():
    return Harness()


class Setup:
    def __init__(self, action):
        self.action = action
        self.calls = 0

    def setup(self, io):
        self.calls += 1
        self.action(io)


def test_subscriptions_and_publishers_are_setup_only(h):
    with pytest.raises(RuntimeError):
        h.io.subscribe(String, 'status')
    with pytest.raises(RuntimeError):
        h.io.publisher(String, 'status')
    found = {}
    h.io.run_setup([Setup(lambda io: found.update(
        latest=io.subscribe(String, 'input'), pub=io.publisher(String, 'status')))])
    assert found['latest'].value is None
    assert found['pub'] is h.node.publishers['status']


def test_shared_state_objects_are_set_up_once(h):
    state = Setup(lambda io: None)
    h.io.run_setup([state, state, Setup(lambda io: None)])
    assert state.calls == 1


def test_latest_keeps_the_newest_message_and_its_age(h):
    seen = []
    found = {}
    h.io.run_setup([Setup(lambda io: found.update(
        latest=io.subscribe(String, 'input', callback=seen.append)))])
    latest = found['latest']
    assert latest.age() == math.inf
    h.node.subscriptions['input'](String(data='a'))
    h.control.steady_clock.seconds = 1.5
    h.node.subscriptions['input'](String(data='b'))
    h.control.steady_clock.seconds = 2.0
    assert latest.value.data == 'b'
    assert latest.age() == pytest.approx(0.5)
    assert [m.data for m in seen] == ['a', 'b']


@pytest.mark.parametrize('topic', [
    'cmd_vel', 'cmd_vel/dig', '/cmd_vel/state', '/robot/cmd_vel/teleop',
    'arm_drum_control/dump', 'arm_drum_controller/commands',
    'base_controller/cmd_vel', 'control/locks/stop', '/robot/control/locks/stop',
])
def test_publishers_refuse_topics_that_reach_the_outputs(h, topic):
    with pytest.raises(ValueError):
        h.io.run_setup([Setup(lambda io: io.publisher(Twist, topic))])


@pytest.mark.parametrize('topic', ['early_dump/status', 'cmd_velocity_debug', 'arm_status'])
def test_publishers_allow_ordinary_topics(h, topic):
    h.io.run_setup([Setup(lambda io: io.publisher(String, topic))])
    assert topic in h.node.publishers


def test_timers_belong_to_the_running_state(h):
    with pytest.raises(RuntimeError):
        h.io.timer(0.1, Mock())
    h.io.begin_scope()
    tick = Mock()
    timer = h.io.timer(0.1, tick)
    h.node.fire(timer)
    assert tick.call_count == 1
    then = Mock()
    h.io.end_scope(then)
    then.assert_called_once_with()
    assert timer.canceled and timer in h.node.destroyed
    timer.callback()  # A callback already queued by the executor.
    assert tick.call_count == 1
    with pytest.raises(ValueError):
        h.io.begin_scope()
        h.io.timer(0.0, Mock())


def test_lease_is_granted_through_routing_and_released_with_zeros(h):
    h.io.begin_scope()
    ready = Mock()
    h.io.acquire_outputs(ready)
    assert h.io.lease_busy
    ready.assert_not_called()
    assert h.control.answer() == 'state'
    lease, error = ready.call_args.args
    assert error is None and lease.active
    assert lease.arm(front_drum=-1.0)
    assert lease.drive(linear=0.2, angular=-0.5)
    assert h.arm_messages() == [[0.0, 0.0, -1.0, 0.0]]
    velocity = h.control.state_velocity_pub.messages[-1]
    assert (velocity.linear.x, velocity.angular.z) == (0.2, -0.5)

    released = Mock()
    lease.release(released)
    assert h.arm_messages()[-1] == [0.0] * 4
    assert h.io.lease_busy and not lease.active
    released.assert_not_called()
    assert h.control.answer() == ''
    released.assert_called_once_with()
    assert not h.io.lease_busy
    h.idle.assert_called()
    assert not lease.arm(front_drum=1.0)
    assert h.arm_messages()[-1] == [0.0] * 4


@pytest.mark.parametrize('blocker', ['child', 'stopping', 'leased'])
def test_acquire_is_refused_while_something_else_owns_the_outputs(h, blocker):
    if blocker == 'leased':
        h.leased()
    else:
        h.io.begin_scope()
        setattr(h, {'child': 'child_busy', 'stopping': 'stopping'}[blocker], True)
    ready = Mock()
    h.io.acquire_outputs(ready)
    lease, error = ready.call_args.args
    assert lease is None and isinstance(error, RuntimeError)
    assert [source for source, _ in h.control.selects] == []


def test_routing_failure_is_reported_and_leaves_outputs_idle(h):
    h.io.begin_scope()
    ready = Mock()
    h.io.acquire_outputs(ready)
    h.control.answer(RuntimeError('Operation interrupted during source transition'))
    lease, error = ready.call_args.args
    assert lease is None and 'interrupted' in str(error)
    assert not h.io.lease_busy


def test_state_completion_releases_a_held_lease_before_advancing(h):
    lease = h.leased()
    timer = h.io.timer(0.1, Mock())
    then = Mock()
    h.io.end_scope(then)
    assert timer.canceled
    assert not lease.active
    assert h.arm_messages()[-1] == [0.0] * 4
    then.assert_not_called()
    assert h.control.answer() == ''
    then.assert_called_once_with()
    assert not h.io.lease_busy


def test_state_completion_during_a_pending_grant_releases_it_without_notifying(h):
    h.io.begin_scope()
    ready = Mock()
    h.io.acquire_outputs(ready)
    then = Mock()
    h.io.end_scope(then)
    then.assert_not_called()
    assert h.control.answer() == 'state'
    ready.assert_not_called()
    assert h.control.answer() == ''
    then.assert_called_once_with()
    assert not h.io.lease_busy


def test_revoke_cuts_off_a_held_lease_and_its_timers(h):
    lease = h.leased()
    tick = Mock()
    timer = h.io.timer(0.1, tick)
    released = Mock()
    h.io.revoke()
    assert timer.canceled
    assert h.arm_messages()[-1] == [0.0] * 4
    assert not h.io.lease_busy and not lease.active
    h.idle.assert_called()
    assert not lease.arm(front_drum=1.0)
    lease.release(released)
    released.assert_not_called()  # The state's scope is gone.
    assert h.control.selects == []


def test_revoke_during_a_pending_grant_waits_for_routing_to_fail(h):
    h.io.begin_scope()
    ready = Mock()
    h.io.acquire_outputs(ready)
    h.stopping = True
    h.io.revoke()
    assert h.io.lease_busy
    h.control.answer(RuntimeError('Operation interrupted during source transition'))
    ready.assert_not_called()
    assert not h.io.lease_busy


def test_watchdog_sends_zeros_while_a_lease_goes_quiet(h):
    lease = h.leased()
    lease.arm(front_drum=-1.0)
    watchdog = h.node.timers[-1]
    h.control.steady_clock.seconds = 0.4
    watchdog.callback()
    assert h.arm_messages() == [[0.0, 0.0, -1.0, 0.0]]
    h.control.steady_clock.seconds = 0.6
    watchdog.callback()
    watchdog.callback()
    assert h.arm_messages()[1:] == [[0.0] * 4, [0.0] * 4]
    h.node.logger.warn.assert_called_once()
    lease.arm(front_drum=-1.0)
    watchdog.callback()
    assert h.arm_messages()[-1] == [0.0, 0.0, -1.0, 0.0]
    lease.release()
    assert watchdog.canceled


def test_commands_must_be_finite(h):
    lease = h.leased()
    with pytest.raises(ValueError):
        lease.arm(front_drum=float('nan'))
    with pytest.raises(ValueError):
        lease.drive(angular=float('inf'))


def test_callback_errors_stop_the_run(h):
    h.io.run_setup([Setup(lambda io: io.subscribe(
        String, 'input', callback=lambda message: 1 / 0))])
    h.node.subscriptions['input'](String())
    h.io.begin_scope()
    h.io.timer(0.1, lambda: [][1])
    h.node.fire()
    assert [type(error) for error in h.errors] == [ZeroDivisionError, IndexError]


def test_close_destroys_everything_once(h):
    h.io.run_setup([Setup(lambda io: (io.subscribe(String, 'input'),
                                      io.publisher(String, 'status')))])
    lease = h.leased()
    h.io.close()
    h.io.close()
    assert not lease.active
    assert ('subscription', 'input') in h.node.destroyed
    assert ('publisher', 'status') in h.node.destroyed
    assert h.node.destroyed.count(('subscription', 'input')) == 1
    with pytest.raises(RuntimeError):
        h.io.timer(0.1, Mock())


class TimedSpin:
    """Example state: lease the outputs and spin the front drum for two seconds."""

    def setup(self, io):
        self.io = io
        self.status = io.publisher(String, 'spin/status')

    def start(self, dispatch, on_complete):
        def ready(lease, error):
            if error is not None:
                on_complete('FAILED')
                return
            started = self.io.now()

            def tick():
                if self.io.now() - started >= 2.0:
                    lease.release(lambda: on_complete('DONE'))
                else:
                    lease.arm(front_drum=-1.0)

            self.io.timer(0.1, tick)
            self.status.publish(String(data='spinning'))

        self.io.acquire_outputs(ready)


def test_fake_io_drives_a_state_without_ros():
    io = FakeIO()
    state = TimedSpin()
    io.run_setup([state])
    outcomes = io.start(state)
    io.grant()
    io.advance(1.0)
    assert io.arm_commands[-1] == (0.0, 0.0, -1.0, 0.0)
    assert outcomes == []
    io.advance(1.5)
    assert outcomes == ['DONE']
    assert io.releases == 1
    assert io.published['spin/status'][0].data == 'spinning'
    with pytest.raises(ValueError):
        io.run_setup([Setup(lambda io: io.publisher(Twist, 'cmd_vel/dig'))])
