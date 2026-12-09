# robot_super_intelligence

## Architecture

This package replaces `robot_state_controller` and owns robot modes, command
routing, and action supervision. Startup uses the manager and standard muxes:

- `manager.py` exposes `/manage_robot` (`autonomy_msgs/ManageRobot`). An operation
  enum selects navigation, dig, dump, or `RUN_MACHINE` (3). A `machine_name`
  string selects a registered machine. It owns parent goals, machine
  execution, deadlines, feedback, and results.
- `arena_markers.py` subscribes to `/arena/markers` and derives the construction
  approach from the published polygon. Enable the marker publisher before starting
  DigTraverseDump (for example, `arena_name:=ARENA_NASA` in startup).
- `child_operation.py` manages one child goal at a time: routing, acceptance,
  cancellation, and terminal results. Ownership is retained through late acceptance.
- `control_routing.py` owns mux selection, locks, stop heartbeat, mode publishing,
  and E-stop/teleop services. All three classes share the existing manager node.
- `operations.py` owns the typed navigation, dig, and dump ROS action clients,
  goal validation, and the translation of standalone `/manage_robot` requests
  into worker goals. Machine states submit the worker goals directly.
- Standard `twist_mux` selects drive commands by priority and lock settings.
  Standard `topic_tools mux` selects the arm/drum input through its service.

`config/control.yaml` holds the standard mux configuration, priorities, shared
lock topic, timeouts, and manager settings. The manager keeps both outputs stopped
while changing sources, waits for previous velocity inputs to expire, then starts
the next operation. Keep `source_transition_sec` at least as large as the longest
normal `twist_mux` input timeout. Navigation selects the zero arm/drum input.
Full-auto dispatches its current step through the same manager path.

`machine.py` executes a graph, and `machine_runner.py` advances it through
state-completion callbacks. Each class under `machines/` defines its own states,
explicit transitions, initial/end states, and successful ending outcomes:

- `FullAutoMachine` (`machine_name: full_auto`): RunStart → construction traversal → dump →
  excavation traversal → excavate → back to construction, until the deadline.
- `RunStartMachine` (`machine_name: run_start`): RunStart → construction traversal → RunEnd.
  It finishes successfully with `CONSTRUCTION_REACHED`; its deadline is a failure.

- `DigTraverseDumpMachine` (`machine_name: dig_traverse_dump`): Excavate (Dig) →
  TraverseToConstruction → DumpMaterial (Dump) → RunEnd, once. Uses the goal's
  `routine_index` for dig/dump. Construction comes from `/arena/markers`: a
  `LINE_STRIP` polygon with namespace `Construction zone`. Traversal reads the
  latest polygon, approaches the midpoint of its highest-local-Y edge, and faces
  inward. Marker pose and frame are respected; visual line height is ignored.
  Goals are rejected until valid geometry is received. Deletion, expiry, or invalid
  geometry before traversal fails the run. A navigation goal already underway
  keeps its target. Finishes with `DUMP_SUCCESS`; failures and deadlines abort.
  This mission defines its named steps, goal builders, and transitions together
  in [`machines/dig_traverse_dump.py`](robot_super_intelligence/machines/dig_traverse_dump.py).
  Each step dispatches one action. An unsuccessful action or missing destination
  reports `FAILED` and ends the run.

Standalone dig/dump operations and machines containing them accept `routine_index`
`0` (Bruno), `1` (frontloader), or `2` (ground drum). Machines pass the same index
to both dig and dump; unsupported indices are rejected before execution.

These missions run in the robot's FULL_AUTO control mode. A new mission using
existing operations can run with the existing action servers. RunStart and
DigTraverseDump receive their construction destination from arena markers.
FullAuto goals are rejected before execution because the current interface has no
excavation-destination source. Its graph remains available for development and tests.

## Ownership and stopping

The robot starts in ESTOP. `/robot_state/estop` (`std_srvs/SetBool`) engages the
stop with `true`; `false` clears it to IDLE without enabling teleop or resuming work.
`/robot_state/teleop` enables teleop with `true`, or selects idle with `false`.
Autonomous goals are explicit and rejected while stopped or busy.

E-stop publishes zero drive commands, selects the zero arm/drum input, and cancels
the child action. Parent goals remain reserved until the child reports a terminal result, including goals still
awaiting acceptance. Completed operations restore TELEOP after the child is
terminal; an explicitly activated E-stop stays latched. The full-auto deadline
succeeds; RunStart and standalone operation deadlines abort. Action cancellation
returns CANCELED; E-stop and mode exit abort the parent.

`twist_mux` input timeouts and the wheel controller's `cmd_vel_timeout` handle
stale drive commands. The manager refreshes the drive lock and publishes zeros
while stopped. The arm/drum controller has no command timeout: lost arm/drum
commands do not automatically stop those joints. No extra watchdog node is used.
Routine servers retain their own control-loop timers and do not change modes.
The legacy mode topics accept stop/teleop/idle requests but cannot start autonomy;
repeated ESTOP requests never toggle it off. The old `/full_auto` action endpoint
is replaced by `/manage_robot` with `operation: 3, machine_name: full_auto`.

## Extending

Each class in `states/` declares allowed `Outcome` values. `enter()` resets data
for each visit; `start(dispatch, on_complete)` calls `on_complete(outcome)` when
finished and returns immediately. States are reused across cycles. Call
`dispatch(goal, on_result)` with the worker's ROS goal, such as
`NavigateToPose.Goal(pose=target)`, `Dig.Goal(index=routine)`, or
`Dump.Goal(index=routine)`. Map the result string to the state's outcome in
`on_result`. For example, `TraverseToStart` and `TraverseToCenterBerm` send
different poses to the same Nav2 action and report distinct mission outcomes.
`cancel()` cleans up local work. The manager cancels and waits for the
dispatched child.

To check typed dispatch and the manager handoff, run from the workspace root
in the ROS 2 Jazzy dev container. Use a separate ROS domain for the mock graph:

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ROS_DOMAIN_ID=57 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  PYTHONPATH="$PWD/src/robot_super_intelligence:$PYTHONPATH" pytest -q \
  src/robot_super_intelligence/test/test_states.py \
  src/robot_super_intelligence/test/test_navigation_results.py \
  src/robot_super_intelligence/test/test_bruno_early_dump.py \
  src/robot_super_intelligence/test/test_manager.py
```

These tests use mock child action servers and exercise goal validation,
completion, cancellation, and mux handoff without starting Gazebo or hardware.

Use an `ActionStep` when the state just needs to build an action goal and report
an outcome. See DigTraverseDump for a mission that runs through the existing
dispatcher without a `StateIO` scope. Other machines use the class-based
states under `states/`. To add one, subclass `State`, export it from
`states/__init__.py`, and add it to the machine's `state_types` and explicit
`transitions`. `start()` is abstract: incomplete states cannot be instantiated.
Require configuration in the constructor rather than accepting missing arguments.
Traversal states inherit `Traverse`, provide a destination callable, and declare a
`success_outcome`. If a previously valid destination disappears during a run,
they report `FAILED`.

### Topics, timers, and outputs from a state (`state_io.py`)

States that need ROS directly override `setup(self, io)`. The manager calls it
once per run, before any state starts, with that run's `StateIO`:

```python
def setup(self, io):
    self.io = io
    self.position = io.subscribe(Position, 'position')        # .value, .age()
    self.status = io.publisher(String, 'early_dump/status')   # ordinary topics only

def start(self, dispatch, on_complete):
    def ready(lease, error):
        if error is not None:
            on_complete(Outcome.FAILED)
            return
        started = self.io.now()
        def tick():
            if self.io.now() - started >= 4.0:
                lease.release(lambda: on_complete(Outcome.DUMP_SUCCESS))
            else:
                lease.arm(front_drum=-1.0)
        self.io.timer(0.1, tick)
    self.io.acquire_outputs(ready)
```

- `subscribe` and `publisher` work only inside `setup`, so connections exist
  before they are needed and nothing accumulates across cycles. Everything is
  destroyed when the run finishes.
- `publisher` refuses topics that reach the robot outputs (`cmd_vel*`,
  `arm_drum_control*`, `arm_drum_controller*`, `base_controller*`, and the
  configured routing and lock topics).
- `timer` belongs to the running state and stops when it calls `on_complete` or
  is canceled.
- `acquire_outputs` asks for the outputs. The grant goes through
  `ControlRouting.select('state')`, the same lock, drain, and mux switch used for
  dispatched actions, onto the `cmd_vel/state` and `arm_drum_control/state`
  inputs. `lease.arm(...)` and `lease.drive(linear, angular)` then reach the
  robot. `lease.release(on_released)` sends zeros and locks the outputs again.
- Cancel, E-stop, deadline, and shutdown revoke the lease: zeros are sent, the
  state's timers stop, and further lease commands are ignored. A lease left held
  when a state completes is released before the machine advances.
- A dispatched operation and a lease never run together; the second one gets
  `CHILD_BUSY` or an error.
- If a lease receives no command for `state_command_timeout_sec` (0.5 s), zeros
  are sent until commands resume, because the arm/drum controller has no timeout.
- An exception in a state's subscription, timer, or lease callback fails the run.

`test/fake_io.py` provides `FakeIO` for testing states without ROS: feed
messages, grant or deny leases, and advance time to fire timers.

Standalone ROS operations are separate adapters in `operations.py`. They own
`client`, `valid(request)`, `send_goal(request, feedback, on_response)`, `source`,
and `mode`; they are not machine states. Register new adapters in the manager's
`operations` mapping and extend `ManageRobot.action` and mux configuration as
needed. Machine `valid()` must reject missing or invalid configuration before a
goal is accepted; `from_goal()` constructs the configured state instances.
Tests cover the graph separately from ROS delegation, cancellation races, and
command routing.

`MachineRunner.start(on_complete)` reports one final outcome. State transitions
are queued through the executor; duplicate and late state callbacks are ignored.
The manager completes action goals directly from callbacks. ROS request Futures
are handled with `add_done_callback`; only the existing service-response boundary
uses a small async adapter so acknowledgements retain their original meaning.

Navigation failures retain these categories through dispatch and traversal states:
`PLANNING_FAILED` for Nav2 codes 208 (no valid path) and 106 (no valid control),
`POSSIBLY_BEACHED` for code 105 (failed to make progress), and
`NAVIGATION_IMPOSSIBLE` for all other navigation errors, including missing or
unknown codes. Successful navigation and manager stop reasons are unchanged.
Traversal dispatch failures also report `NAVIGATION_IMPOSSIBLE`; a missing arena
destination before dispatch still reports `FAILED`.

These outcomes are available for machine transitions; the existing machine
graphs have not been wired to them. A new outcome without a corresponding
transition currently ends the machine with `FAILED` through the runner's
transition-error handler. No reduced-cost retry or beaching recovery is enabled.

For a new machine, subclass `Machine` under `machines/`, defining `state_types`,
`initial_state`, `end_state`, `transitions`, and `success_outcomes`. Export the
class and register its string name in `MACHINES` in `machines/__init__.py`.
No action-interface change is needed. Empty or unknown machine names are rejected.

## BrunoEarlyDump

`states/bruno_early_dump.py` dumps at the centre of the berm early in a run.
Starting at the berm centre facing the wall with full drums, it raises both
arms to `DUMP_ARM_TARGET` using `position` feedback, turns `turn_angle`
(+90 degrees by default), spins the drums in the dump direction for
`dump_time_sec` (3-5 s, default 4), stops them, and turns back to its starting
heading. Arms and drums are driven directly through a StateIO lease, not the
Dump action.

`BrunoEarlyDump('nav')` turns with Nav2 goals in the odometry frame;
`BrunoEarlyDump('direct')` turns through the lease, closing the loop on `odom`
yaw. In direct mode, less than 5 degrees of progress in 3 s, or more than 15 s,
counts as a failed turn.

- `EARLY_DUMP_SUCCESS`: every step finished.
- `POSSIBLY_BEACHED`: a turn failed (any Nav2 failure, or a direct-mode stall
  or timeout).
- `FAILED`: no odometry within 2 s of starting or lost while turning, no arm
  feedback, arms too slow to reach the dumping height, or the outputs could not
  be leased.

`DUMP_ARM_TARGET` (0.6) is a placeholder until the dumping height is measured.
All thresholds are constructor arguments.

```bash
# Drive to the berm centre, then early-dump (Nav2 turns / direct turns).
ros2 action send_goal /manage_robot autonomy_msgs/action/ManageRobot '{operation: 3, machine_name: early_dump_test, time_limit_sec: 120.0}' --feedback
ros2 action send_goal /manage_robot autonomy_msgs/action/ManageRobot '{operation: 3, machine_name: early_dump_test_direct, time_limit_sec: 120.0}' --feedback
```

## Run

`one_cycle` defines its own action graph for digging, navigating to construction,
dumping, and returning to the `Excavation approach` arena marker. It finishes with
`EXCAVATION_REACHED`. NASA's approach is at
`(2.5, 3.875)` in `map`, on the excavation/obstacle border halfway between the
top wall and the pillar's upper face, facing into excavation (-X). Both arena
destinations must be available before acceptance. The return uses the latest
approach marker; a missing, invalid, deleted, or expired marker fails traversal.
`completed_cycles` increments after dumping, as in DigTraverseDump; return
failure still aborts the goal. Enable the arena publisher with
`arena_name:=ARENA_NASA` and restart it after rebuilding `robot_navigation`.

```bash
ros2 action send_goal /manage_robot autonomy_msgs/action/ManageRobot '{operation: 3, machine_name: one_cycle, routine_index: 0, time_limit_sec: 180.0}' --feedback
```

```bash
ros2 service call /robot_state/estop std_srvs/srv/SetBool '{data: false}'
# Full excavation loop (currently rejected: excavation destination is not configured)
ros2 action send_goal /manage_robot autonomy_msgs/action/ManageRobot '{operation: 3, machine_name: full_auto, time_limit_sec: 600.0}' --feedback
# One dig / traverse / dump, using the published arena markers.
ros2 action send_goal /manage_robot autonomy_msgs/action/ManageRobot '{operation: 3, machine_name: dig_traverse_dump, routine_index: 0, time_limit_sec: 120.0}' --feedback
# Short startup sequence instead
ros2 action send_goal /manage_robot autonomy_msgs/action/ManageRobot '{operation: 3, machine_name: run_start, time_limit_sec: 30.0}' --feedback
```
