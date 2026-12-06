"""ROS access for machine states: topics, timers, and leased robot outputs.

The manager creates one StateIO per machine run and gives it to every state's
``setup``. States then use it to

* subscribe to topics and read the latest message (``subscribe``),
* publish to ordinary, non-motor topics (``publisher``),
* run non-blocking loops scoped to the running state (``timer``), and
* command arms, drums, and wheels through an output lease (``acquire_outputs``).

Motor commands never bypass the manager. A lease is granted through
``ControlRouting.select('state')``, the same lock, drain, and mux switch that
dispatched actions use, and ``stop_run`` revokes it. Ordinary publishers are
refused on any topic that reaches the robot's outputs.
"""

import math

from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray


# Topic families that reach the drive or arm/drum controllers, with or without
# a mux in between. Configured routing topics are added by ControlRouting.
MOTOR_TOPIC_PREFIXES = ('cmd_vel', 'arm_drum_control', 'arm_drum_controller', 'base_controller')

IDLE = 'IDLE'
ACQUIRING = 'ACQUIRING'
HELD = 'HELD'
RELEASING = 'RELEASING'

WATCHDOG_PERIOD_SEC = 0.1


class Latest:
    """The most recent message received by one subscription."""

    def __init__(self, clock):
        self._clock = clock
        self._received = None
        self.value = None

    def _update(self, message):
        self.value = message
        self._received = self._clock.now()

    def age(self):
        """Seconds since the last message, or infinity before the first one."""
        if self._received is None:
            return math.inf
        return (self._clock.now() - self._received).nanoseconds / 1e9


class Lease:
    """Permission to command the robot's outputs, valid until released or revoked."""

    def __init__(self, io):
        self._io = io

    @property
    def active(self):
        return self._io._lease is self and self._io._lease_state == HELD

    def arm(self, front_arm=0.0, back_arm=0.0, front_drum=0.0, back_drum=0.0):
        """Send arm/drum velocities. Returns False once the lease is no longer active."""
        return self._io._command(self, arm=(front_arm, back_arm, front_drum, back_drum))

    def drive(self, linear=0.0, angular=0.0):
        """Send a forward and turning velocity. Returns False once the lease is inactive."""
        return self._io._command(self, drive=(linear, angular))

    def release(self, on_released=None):
        """Send zeros, lock outputs again, then call on_released()."""
        self._io._release(self, on_released)


class StateIO:
    """One machine run's subscriptions, publishers, timers, and output lease."""

    def __init__(self, node, control, child_busy, is_stopping, on_idle, on_error):
        self.node = node
        self.control = control
        self._child_busy = child_busy
        self._is_stopping = is_stopping
        self._on_idle = on_idle
        self._on_error = on_error
        self._clock = control.steady_clock
        self._entities = []
        self._timers = []
        self._setting_up = False
        self._scope = 0
        self._scope_open = False
        self._closed = False
        self._lease = None
        self._lease_state = IDLE
        self._lease_waiters = []
        self._last_command = None
        self._stale = False
        self._watchdog = None

    # Setup: once per run, before any state starts.

    def run_setup(self, states):
        """Call setup(io) once for each distinct state object."""
        self._setting_up = True
        try:
            seen = set()
            for state in states:
                if id(state) in seen:
                    continue
                seen.add(id(state))
                setup = getattr(state, 'setup', None)
                if setup is not None:
                    setup(self)
        finally:
            self._setting_up = False

    def subscribe(self, msg_type, topic, callback=None, qos=10):
        """Subscribe for this run. Returns a Latest holding the newest message.

        The optional callback runs on every message, whether or not the state
        that created it is currently running.
        """
        self._require_setup('subscribe')
        latest = Latest(self._clock)

        def received(message):
            latest._update(message)
            if callback is not None:
                self._guard(callback, message)

        subscription = self.node.create_subscription(msg_type, topic, received, qos)
        self._entities.append(lambda: self.node.destroy_subscription(subscription))
        return latest

    def publisher(self, msg_type, topic, qos=10):
        """Create a publisher for this run on a topic that cannot move the robot."""
        self._require_setup('publisher')
        if self.is_motor_topic(topic):
            raise ValueError(f'{topic} reaches the robot outputs; use acquire_outputs()')
        publisher = self.node.create_publisher(msg_type, topic, qos)
        self._entities.append(lambda: self.node.destroy_publisher(publisher))
        return publisher

    def is_motor_topic(self, topic):
        name = topic.strip('/')
        namespace = self.node.get_namespace().strip('/')
        if namespace and name.startswith(namespace + '/'):
            name = name[len(namespace) + 1:]
        if name in self.control.motor_topics():
            return True
        return any(name == prefix or name.startswith(prefix + '/')
                   for prefix in MOTOR_TOPIC_PREFIXES)

    # Running state: timers and the output lease.

    @property
    def logger(self):
        return self.node.get_logger()

    def now(self):
        """Steady-clock seconds, for timing work inside a state."""
        return self._clock.now().nanoseconds / 1e9

    def timer(self, period_sec, callback):
        """Repeat callback until the running state completes or is canceled."""
        self._require_scope('timer')
        if not math.isfinite(period_sec) or period_sec <= 0:
            raise ValueError('period_sec must be positive and finite')
        scope = self._scope

        def fire():
            if self._in_scope(scope):
                self._guard(callback)

        timer = self.node.create_timer(period_sec, fire, clock=self._clock)
        self._timers.append(timer)
        return timer

    @property
    def lease_busy(self):
        """True from an acquire request until outputs are locked again."""
        return self._lease_state != IDLE

    def acquire_outputs(self, on_ready):
        """Request the outputs; later calls on_ready(lease, None) or on_ready(None, error)."""
        self._require_scope('acquire_outputs')
        scope = self._scope

        def ready(lease, error):
            if self._in_scope(scope):
                self._guard(on_ready, lease, error)

        if self._closed or self._is_stopping():
            ready(None, RuntimeError('The run is stopping'))
            return
        if self._lease_state != IDLE:
            ready(None, RuntimeError('The outputs are already leased'))
            return
        if self._child_busy():
            ready(None, RuntimeError('A dispatched operation owns the outputs'))
            return
        lease = Lease(self)
        self._lease = lease
        self._lease_state = ACQUIRING

        def selected(error):
            if self._lease is not lease:
                return
            if error is not None:
                self._set_idle()
                ready(None, error)
                return
            self._lease_state = HELD
            if self._closed or not self._in_scope(scope):
                # The state ended or the run closed while the grant was pending.
                self._release(lease, None)
                return
            self._start_watchdog()
            ready(lease, None)

        self.control.select('state', selected)

    # Manager and runner hooks.

    def begin_scope(self):
        """Mark the start of one state invocation."""
        self._scope += 1
        self._scope_open = True

    def end_scope(self, then):
        """Close the running state's scope, release any lease, then call then()."""
        self._close_scope()
        if self._lease_state == IDLE:
            then()
            return
        self._lease_waiters.append(then)
        if self._lease_state == HELD:
            self._release(self._lease, None)
        # ACQUIRING releases when the grant arrives; RELEASING is already on its way.

    def revoke(self):
        """Cut off the running state after the manager has locked the outputs."""
        self._close_scope()
        if self._lease_state == HELD:
            self._publish_zero()
            self._set_idle()
        # A pending grant fails because the run is stopping; a release finishes normally.

    def close(self):
        """Destroy everything this run created. Safe to call more than once."""
        if self._closed:
            return
        self._closed = True
        self.revoke()
        for destroy in reversed(self._entities):
            try:
                destroy()
            except Exception as error:
                self.logger.error(f'Cannot destroy state entity: {error}')
        self._entities.clear()

    # Internals.

    def _require_setup(self, name):
        if not self._setting_up:
            raise RuntimeError(f'{name}() is only available inside setup(io)')

    def _require_scope(self, name):
        if not self._scope_open or self._closed:
            raise RuntimeError(f'{name}() is only available while a state is running')

    def _in_scope(self, scope):
        return self._scope_open and self._scope == scope and not self._closed

    def _guard(self, callback, *args):
        try:
            callback(*args)
        except Exception as error:
            self.logger.error(f'State callback failed: {error}')
            self._on_error(error)

    def _close_scope(self):
        self._scope_open = False
        self._scope += 1
        for timer in self._timers:
            timer.cancel()
            self.node.destroy_timer(timer)
        self._timers.clear()

    def _command(self, lease, arm=None, drive=None):
        if self._lease is not lease or self._lease_state != HELD:
            return False
        values = arm if arm is not None else drive
        if not all(math.isfinite(value) for value in values):
            raise ValueError('Output commands must be finite')
        if arm is not None:
            self.control.state_arm_pub.publish(
                Float64MultiArray(data=[float(value) for value in arm]))
        else:
            velocity = Twist()
            velocity.linear.x = float(drive[0])
            velocity.angular.z = float(drive[1])
            self.control.state_velocity_pub.publish(velocity)
        self._last_command = self._clock.now()
        self._stale = False
        return True

    def _release(self, lease, on_released):
        scope = self._scope

        def notify():
            if on_released is not None and self._in_scope(scope):
                self._guard(on_released)

        if self._lease is not lease or self._lease_state != HELD:
            # Already released or revoked: report once the outputs are idle.
            if self._lease_state == IDLE or self._lease is not lease:
                notify()
            else:
                self._lease_waiters.append(notify)
            return
        self._lease_state = RELEASING
        self._stop_watchdog()
        self._publish_zero()

        def released(error):
            if error is not None:
                self.logger.error(f'Cannot release state outputs: {error}')
                self._on_error(error)
            self._set_idle()
            notify()

        self.control.select('', released)

    def _set_idle(self):
        self._lease = None
        self._lease_state = IDLE
        self._stop_watchdog()
        waiters, self._lease_waiters = self._lease_waiters, []
        for waiter in waiters:
            waiter()
        self._on_idle()

    def _publish_zero(self):
        self.control.state_arm_pub.publish(Float64MultiArray(data=[0.0] * 4))
        self.control.state_velocity_pub.publish(Twist())

    def _start_watchdog(self):
        self._last_command = self._clock.now()
        self._stale = False
        self._watchdog = self.node.create_timer(
            WATCHDOG_PERIOD_SEC, self._check_commands, clock=self._clock)

    def _stop_watchdog(self):
        if self._watchdog is not None:
            self._watchdog.cancel()
            self.node.destroy_timer(self._watchdog)
            self._watchdog = None

    def _check_commands(self):
        if self._lease_state != HELD:
            return
        age = (self._clock.now() - self._last_command).nanoseconds / 1e9
        if age <= self.control.state_command_timeout_sec:
            return
        if not self._stale:
            self._stale = True
            self.logger.warn('Leased outputs received no command recently; sending zeros')
        # The arm/drum controller has no timeout, so keep the zeros coming.
        self._publish_zero()
