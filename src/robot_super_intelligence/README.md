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
- [`BrunoOneCycle`](robot_super_intelligence/machines/bruno_one_cycle.py)
  (`machine_name: bruno_one_cycle`) runs EnableBermObstacle → Excavate →
  RaiseArmsFully → TraverseToConstruction → AlignToBerm → DisableBermObstacle →
  BrunoEnterBerm → BrunoEarlyDump → BrunoExitBerm → RestoreBermObstacle →
  BrunoTraverseToExcavation → RunEnd. `RaiseArmsFully` waits for Bruno's
  `/raise_arms` action at height `1.0`; a failed raise ends the run before traversal.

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

## Traversal goals

Machine traversals call `/navigate_to_region` using
`robot_action_interfaces/action/NavigateToRegion`. The navigation launch starts
the [region server](../robot_navigation/README.md#navigate-to-a-region).
Standalone `ManageRobot.NAVIGATE` requests still use Nav2's `/navigate_to_pose`.
Both use the manager's existing navigation command source and cancellation path.

Each state supplies its own `GoalTolerance`. The X and Y columns give the
maximum absolute errors in the target frame. Both limits must hold.

| Destination | X | Y | Heading error |
| --- | ---: | ---: | ---: |
| Construction before alignment or further navigation, including `run_start` | 0.15 m | 0.50 m | Any |
| Construction before direct entry or dumping (`berm_entry_test`, `dig_traverse_dump`) | 0.15 m | 0.20 m | 0.20 rad |
| Bruno's orange-first return to excavation | 0.50 m | 0.30 m | 30° |
| Start, berm center and other traversals | 0.20 m | 0.20 m | 0.20 rad |

The server still plans to the nominal target. A keepout mask covering the
robot's footprint at that pose can prevent planning even when another pose
in the region would fit. If Nav2 finishes outside the requested limits, the
region server reports `OUTSIDE_REGION` and the traversal fails.

## Berm obstacle states

Run these machines with the navigation stack and the NASA arena markers.
Each first enables the keepout and waits for confirmation before moving.

| Machine | When the keepout is disabled | When it is enabled again |
| --- | --- | --- |
| `bruno_one_cycle` | After alignment at staging | After reversing to staging, before planning the return to excavation |
| `berm_entry_test` | After arriving at staging with the requested heading | At run end after reversing to staging |
| `early_dump_test` and `early_dump_test_direct` | After staging, before navigating to the berm center | At run end after dumping |
| `start_berm_test` | After reaching the start approach | At run end after the beaching check |

`RestoreBermObstacle` reuses the enable state on Bruno's return leg. If a
run stops after requesting a disable, the manager also attempts to restore
the mask unless it already received confirmation. This includes cancellation,
failure, E-stop and deadline expiry. The manager keeps outputs locked during
cleanup and waits up to two seconds of steady time. If restoration fails, it
logs the error and reports `FAILED` for an otherwise successful run. A prior
failure or cancellation keeps its original outcome.

`EnableBermObstacle` and `DisableBermObstacle` share the manager's
`berm_obstacle_client` for [`/SetBermObstacle`](../robot_navigation/README.md#set-the-berm-obstacle)
(`std_srvs/srv/SetBool`). Pass that client to either state's constructor.
The states send no motion commands and leave mux selection unchanged.

| State | Request | Successful outcome |
| --- | --- | --- |
| `EnableBermObstacle` | `data: true` | `BERM_OBSTACLE_ENABLED` |
| `DisableBermObstacle` | `data: false` | `BERM_OBSTACLE_DISABLED` |

Both states wait asynchronously for a positive service response. An absent
service, a rejected request or a failed call returns `FAILED`. The mission
deadline bounds the wait. The response acknowledges the requested mask state.
Each costmap applies the mask on its next update. Canceling a state ignores
late replies but cannot undo a request already received by the service.

To check the states in the Jazzy container after building the package, run
these tests from the workspace root. They use a mock service in a separate
ROS domain and require neither Gazebo nor hardware.

```bash
source setup_terminal.sh
ROS_DOMAIN_ID=57 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  python3 -m pytest -q src/robot_super_intelligence/test/test_berm_obstacle.py \
  src/robot_super_intelligence/test/test_bruno_one_cycle.py \
  src/robot_super_intelligence/test/test_manager.py -k 'berm or early_dump or bruno_one_cycle'
```

Expect enable, disable and restore requests in that order for a completed
entry. Canceling during disable should restore the mask without starting a drive.

## Ownership and stopping

The robot starts in ESTOP. Send `true` to `/robot_state/estop` (`std_srvs/SetBool`)
to engage the stop. Sending `false` to that service is the only way to clear it.
A successful clear selects TELEOP. `/robot_state/teleop` enables teleop with
`true` after E-stop is cleared, or engages E-stop with `false` while teleop is active.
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
The legacy mode topics accept ESTOP and TELEOP requests. Autonomous work starts
through `/manage_robot`. The old `/full_auto` action endpoint
is replaced by `/manage_robot` with `operation: 3, machine_name: full_auto`.

## Extending

Each class in `states/` declares allowed `Outcome` values. `enter()` resets data
for each visit; `start(dispatch, on_complete)` calls `on_complete(outcome)` when
finished and returns immediately. States are reused across cycles. Call
`dispatch(goal, on_result)` with the worker's ROS goal, such as
`NavigateToRegion.Goal(target_pose=target, tolerance=limits)`, `Dig.Goal(index=routine)`, or
`Dump.Goal(index=routine)`. Map the result string to the state's outcome in
`on_result`. For example, `TraverseToStart` and `TraverseToCenterBerm` send
different poses to the region server and report distinct mission outcomes.
`cancel()` cleans up local work. The manager cancels and waits for the
dispatched child.

To check typed dispatch and the manager handoff, run from the workspace root
in the ROS 2 Jazzy dev container. Use a separate ROS domain for the mock graph:

```bash
source setup_terminal.sh
colcon build --symlink-install --packages-up-to robot_super_intelligence
source setup_terminal.sh
ROS_DOMAIN_ID=57 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  colcon test --packages-select robot_super_intelligence --python-testing pytest
colcon test-result --test-result-base build/robot_super_intelligence --verbose
```

Expect zero failures. These tests use mock child action servers and exercise goal validation,
completion, cancellation, and mux handoff without starting Gazebo or hardware.

Use an `ActionStep` when the state just needs to build an action goal and report
an outcome. See DigTraverseDump for an example. Other machines use the
class-based states under `states/`. To add one, subclass `State`, export it from
`states/__init__.py`, and add it to the machine's `state_types` and explicit
`transitions`. `start()` is abstract: incomplete states cannot be instantiated.
Require configuration in the constructor rather than accepting missing arguments.
Traversal states inherit `Traverse`, provide a destination callable, and declare a
`success_outcome`. Override the state's `tolerance` to change its arrival
limits. `Traverse.make_goal()` reads the current destination and copies the
tolerances into each request. If a previously valid destination disappears during a run,
they report `FAILED`.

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

BrunoOneCycle ends the run with the reported navigation failure.
Graphs missing a transition for an outcome end with `FAILED` through the
runner's transition-error handler. No reduced-cost retry or beaching recovery
is enabled.

For a new machine, subclass `Machine` under `machines/`, defining `state_types`,
`initial_state`, `end_state`, `transitions`, and `success_outcomes`. Export the
class and register its string name in `MACHINES` in `machines/__init__.py`.
No action-interface change is needed. Empty or unknown machine names are rejected.

## BrunoEarlyDump

`states/bruno_early_dump.py` dumps at the centre of the berm early in a run.
Starting at the berm centre facing the wall with full drums, it raises both
arms to `DUMP_ARM_HEIGHT` through the supervised `RaiseArms` action, turns `turn_angle`
(+90 degrees by default), spins the drums in the dump direction for
`dump_time_sec` (3-5 s, default 4), stops them, and returns to the berm's
wall-facing heading. The supervised `EmptyDrums` action runs the selected
drums without commanding translation and stops them before the return turn.
Both turns use absolute `robot_action_interfaces/action/Spin` goals.
The berm marker defines the wall-facing heading. The first turn targets
the sideways heading, and the return turn targets the wall-facing heading.
Both goals carry the marker frame, which Spin resolves against its odometry frame.

- `EARLY_DUMP_SUCCESS`: every step finished.
- `POSSIBLY_BEACHED`: the Spin worker stalled or timed out.
- `FAILED`: the berm heading could not be resolved, Spin lost odometry,
  or an arm or drum operation failed.

`DUMP_ARM_HEIGHT` (0.4, corresponding to 0.6 actuator extension) is a placeholder
until the dumping height is measured.
Launch Gazebo with RTAB-Map and Nav2 enabled. The test navigates to the
staging pose at map Y = 2.40 m, then to the center of the published `Berm` marker,
facing the construction wall.
`early_dump_test_direct` remains an alias for the same Gazebo mission.

```bash
ros2 action send_goal /manage_robot autonomy_msgs/action/ManageRobot '{operation: 3, machine_name: early_dump_test, time_limit_sec: 120.0}' --feedback
```

## Berm entry and exit

`berm_entry_test` and `bruno_one_cycle` both wait for `RaiseArmsFully`
to succeed at height 1.0 before navigating to staging. If the lift fails,
the run ends with the keepout enabled. The staging pose is on the centerline
of the `Berm` marker at map Y = 2.40 m.

In the NASA arena, `BrunoEnterBerm` drives toward the wall to map Y = 0.90 m.
With both arms fully raised, the simulated collision meshes sweep a radius
of about 0.703 m. At the closest accepted Y of 0.89 m, the estimated wall
gap is about 0.19 m assuming no drift. Nav2 still uses its fixed padded
footprint for planning. The later raise request in `BrunoEarlyDump` leaves
already raised arms up.
After `BrunoEarlyDump` turns back toward the wall, `BrunoExitBerm` reverses
to the staging Y of 2.40 m.

Both legs use `/drive_straight` with a 0.01 m Y tolerance. In the NASA arena
the nominal 1.50 m entry allows for the staging Y tolerance plus 0.05 m.
The entry limit is 1.75 m for `berm_entry_test` and 2.05 m for
`bruno_one_cycle`. Both exit limits are 1.75 m. Reaching the travel
limit without reaching the target fails the leg. A failed entry prevents
dumping. Check clearance during the turn as well as the straight drive.

From the workspace root in the Jazzy dev container, run the Gazebo script.
It rebuilds the shared action and its clients before launching.

```bash
source /opt/ros/jazzy/setup.bash
./gazebo_nav_deploy.sh choose_sim_map:=arena_nasa_copy2.world
```

After Nav2 is active and the arena markers are published, run in a second
terminal in the same container:

```bash
source setup_terminal.sh
ros2 service call /robot_state/estop std_srvs/srv/SetBool '{data: false}'
ros2 action send_goal /manage_robot autonomy_msgs/action/ManageRobot \
  '{operation: 3, machine_name: berm_entry_test, time_limit_sec: 180.0}' --feedback
```

Check that feedback shows `RaiseArmsFully` before `TraverseToBermStaging`.
In another sourced terminal, check the Y translation at entry and exit.
In RViz, display `/berm_mask` as a Map with transient local durability.
The berm should be marked during the approach, clear during entry, dumping
and reverse, then marked again at `BERM_EXITED`. Cancel during entry in a
second Gazebo run and check that the mask returns.

```bash
ros2 run tf2_ros tf2_echo map base_link
```

## Run

### BrunoOneCycle in Gazebo

Launch with `./gazebo_nav_deploy.sh arena_name:=ARENA_NASA`.
After clearing E-stop in simulation, wait for the `Construction zone`, `Berm`,
and `Excavation approach` markers on `/arena/markers`. The manager requires
all three before accepting the mission. This cycle uses Bruno (routine 0) only.

```bash
ros2 action send_goal /manage_robot autonomy_msgs/action/ManageRobot '{operation: 3, machine_name: bruno_one_cycle, routine_index: 0, time_limit_sec: 180.0}' --feedback
```

At the construction approach, `AlignToBerm` sends an absolute `/robot_spin`
goal using the berm's wall-facing yaw and frame. Bruno turns in place with
blue toward the wall. A missing heading or failed spin ends the run before
dumping. The cycle uses the [straight berm drives](#berm-entry-and-exit) to
enter at map Y = 0.90 m and reverse to Y = 2.40 m after the sideways dump.
A successful dump increments `completed_cycles`.

`BrunoTraverseToExcavation` keeps the approach position and rotates the
navigation goal 180° so orange faces into excavation. In the NASA arena,
expect Bruno at `(2.5, 3.875)` in `map` with orange toward −X and blue toward
+X. Only successful arrival returns `EXCAVATION_REACHED`. A failed return
aborts the mission even after a successful dump.

### Three-cycle Bruno full auto

In Gazebo, start at the excavation approach and wait for the same markers
as `bruno_one_cycle`, plus `Start approach`. After clearing the software
E-stop, send the full-auto goal from a sourced terminal.

```bash
ros2 action send_goal /manage_robot autonomy_msgs/action/ManageRobot \
  '{operation: 3, machine_name: full_auto, routine_index: 0, time_limit_sec: 600.0}' --feedback
```

The first two dumps are followed by berm exit, excavation approach, Start
approach, and a return to excavation for the next dig. The Start goal uses
the same orange-facing orientation as the excavation return goal. With
the third successful `BrunoEarlyDump`, the routine ends inside the berm,
restores the berm obstacle, and reports `EARLY_DUMP_SUCCESS` with
`completed_cycles: 3`. A failed leg or deadline aborts the run.
The Start approach in the bundled layout is a placeholder. Verify its
location before a hardware trial.

### Other manager commands

```bash
ros2 service call /robot_state/estop std_srvs/srv/SetBool '{data: false}'
# One dig / traverse / dump, using the published arena markers.
ros2 action send_goal /manage_robot autonomy_msgs/action/ManageRobot '{operation: 3, machine_name: dig_traverse_dump, routine_index: 0, time_limit_sec: 120.0}' --feedback
# Short startup sequence instead
ros2 action send_goal /manage_robot autonomy_msgs/action/ManageRobot '{operation: 3, machine_name: run_start, time_limit_sec: 30.0}' --feedback
```
