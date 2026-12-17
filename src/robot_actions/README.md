# robot_actions

This package hosts ROS 2 action servers for robot-specific operations.

| Action | Type | Executable |
| --- | --- | --- |
| `/dig` | `autonomy_msgs/action/Dig` | `dig_node` |
| `/dump` | `autonomy_msgs/action/Dump` | `dump_node` |
| `/raise_arms` | `robot_action_interfaces/action/RaiseArms` | `raise_arms` |
| `/empty_drums` | `robot_action_interfaces/action/EmptyDrums` | `empty_drums` |
| `/robot_spin` | `robot_action_interfaces/action/Spin` | `spin` |
| `/drive_straight` | `robot_action_interfaces/action/DriveStraight` | `drive_straight` |

Normal robot startup launches Dig and Dump. The servers use `rclpy` to run
their selected robot routines and send feedback. Dig reads `/position`
(`serial_msgs/msg/Position`) and Dump reads `/arm_control_mode`
(`robot_control_msgs/msg/ArmControlMode`). They publish `Twist` commands on
`/cmd_vel/dig` and `/cmd_vel/dump` and `Float64MultiArray` commands on
`/arm_drum_control/dig` and `/arm_drum_control/dump` for the manager's muxes.
Bruno Dig commands both drums at `-1.0` by default while lowering and digging.
It stops the drums when raising the arms. Bruno Dump and EmptyDrums command
positive speed in the opposite direction to empty the drums.

Run `python3 -m pytest -q src/robot_actions/test` from a sourced, built Jazzy
workspace to check the routines and their action lifecycle with mocked ROS
objects. The tests run without Gazebo or hardware.

The Spin worker reads `nav_msgs/msg/Odometry`. Startup selects
`/ground_truth/odom` in Gazebo and `/odom_corrected`
on other backends. A standalone worker accepts an `odom_topic` parameter.
Spin goals use radians. `index: 0` requests a relative turn, and `index: 1`
requests an absolute heading. Set `frame_id` to use a different frame
such as `map`. The worker resolves it through TF and aborts without turning
if the transform is unavailable. The `/robot_spin` node's `speed` parameter
sets the positive angular speed in rad/s and defaults to 1.2. The worker reads
it when it accepts a goal and commands that speed throughout the turn.
It publishes angular velocity
on `/cmd_vel/spin` (`geometry_msgs/msg/Twist`). It stops on every terminal
outcome and reports the signed angle it measured. The shared velocity mux
includes the Spin input for the supervised `spin_test` missions and
early-dump turns.

## DriveStraight

Pass a positive `distance` in meters to drive forward or a negative distance
to reverse. The `/drive_straight` node reads the `speed` parameter (0.2 m/s by
default) when it accepts a goal. It publishes `geometry_msgs/msg/Twist` on
`/cmd_vel/drive_straight` through the command mux and measures signed progress
along the heading at the start of the drive. Angular velocity stays at zero.
With an empty `target_y_frame` the worker stops at the requested distance.

Set `target_y_frame` and `target_y` to stop at a Y coordinate instead. For
example, `{distance: 0.85, target_y_frame: map, target_y: 0.90}` drives forward
up to 0.85 m. The worker transforms each odometry pose into the requested
frame at each control tick, slows near the target and stops within 0.01 m.
It reports `FRAME_UNAVAILABLE` for missing or stale TF, `TARGET_UNREACHABLE`
if the drive direction cannot approach the target, or `DISTANCE_LIMIT` if
travel runs out. Both modes stop on cancellation, timeout or odometry loss.
The worker does not steer or check the Nav2 costmap.

Startup uses `/ground_truth/odom` and simulation time in Gazebo and
Point-LIO's `/aft_mapped_to_init` on other backends. Run the supervised
[berm entry and exit mission](../robot_super_intelligence/README.md#berm-entry-and-exit)
to exercise both directions in Gazebo.

## Test Spin in Gazebo

From the Jazzy dev container, start the simulation:

```bash
./deploy.sh robot_backend:=gazebo
```

After the robot has spawned, run from a second terminal in the same container:

```bash
source setup_terminal.sh
ros2 param set /robot_spin speed 0.3
ros2 service call /robot_state/estop std_srvs/srv/SetBool '{data: false}'
ros2 action send_goal /manage_robot autonomy_msgs/action/ManageRobot \
  '{operation: 3, machine_name: spin_test, time_limit_sec: 20.0}' --feedback
```

In clear space, expect a counterclockwise turn of about 90 degrees with zero
commanded forward velocity at a constant 0.3 rad/s yaw command, followed by
`SPIN_SUCCESS`. To watch measured yaw
while the goal runs, use another sourced terminal:

```bash
ros2 topic echo /robot_spin/_action/feedback --field feedback.turned_angle
```

For a drift check, run these from a sourced terminal with E-stop clear. Each
command runs one goal and prints the maximum XY displacement from its starting
position and the settled yaw one second after the result.

```bash
python3 scripts/measure_spin.py
python3 scripts/measure_spin.py --clockwise
```

To check the stop path, send another goal and call `/robot_state/estop`
with `{data: true}` while it's turning. Expect the robot to stop and the
mission to abort with `ESTOP`.

## RaiseArms

Startup launches `/raise_arms`. It accepts Bruno (`index: 0`) and a normalized
`height` from 0 (fully lowered) to 1 (fully raised, the default). It uses fresh
`/position` feedback from `serial_msgs` and reports each arm's extension. Each
arm stops once its extension is at or below `1.0 - height` with a tolerance of
`0.000001` for feedback rounding. The manager selects
the worker's `/arm_drum_control/raise_arms` mux input. Success, cancellation,
timeout, and feedback loss all end with zero commands.

To test through the manager in Gazebo, run the
[early-dump mission](../robot_super_intelligence/README.md#brunoearlydump).
Expect the arms to reach the target before the first turn.

## EmptyDrums

`/empty_drums` currently accepts Bruno (`index: 0`). Select the front drum,
back drum, or both. The worker runs them in the emptying direction for the
requested duration and publishes zero commands on completion or cancellation.
The manager selects `/arm_drum_control/empty_drums`. The worker commands
zero arm and drive velocity.

Run the [Gazebo early-dump mission](../robot_super_intelligence/README.md#brunoearlydump)
to verify that both drums run for four seconds between the two turns.
