# robot_actions

This package hosts ROS 2 action servers for robot-specific operations.

| Action | Type | Executable |
| --- | --- | --- |
| `/dig` | `autonomy_msgs/action/Dig` | `dig_node` |
| `/dump` | `autonomy_msgs/action/Dump` | `dump_node` |
| `/raise_arms` | `robot_action_interfaces/action/RaiseArms` | `raise_arms` |
| `/robot_spin` | `robot_action_interfaces/action/Spin` | `spin` |

Normal robot startup launches Dig and Dump. The servers use `rclpy` to run
their selected robot routines and send feedback. Dig reads `/position`
(`serial_msgs/msg/Position`) and Dump reads `/arm_control_mode`
(`robot_control_msgs/msg/ArmControlMode`). They publish `Twist` commands on
`/cmd_vel/dig` and `/cmd_vel/dump` and `Float64MultiArray` commands on
`/arm_drum_control/dig` and `/arm_drum_control/dump` for the manager's muxes.

Run `python3 -m pytest -q src/robot_actions/test` from a sourced, built Jazzy
workspace to check the routines and their action lifecycle with mocked ROS
objects. The tests run without Gazebo or hardware.

The Spin worker reads `nav_msgs/msg/Odometry`. Startup selects
`/ground_truth/odom` in Gazebo and Point-LIO's `/aft_mapped_to_init`
on other backends. A standalone worker accepts an `odom_topic` parameter.
Spin goals use radians. `index: 0` requests a relative turn, and `index: 1`
requests an absolute heading in the selected odometry frame.
It publishes angular velocity
on `/cmd_vel/spin` (`geometry_msgs/msg/Twist`). It stops on every terminal
outcome and reports the signed angle it measured. The shared velocity mux
includes the Spin input for the supervised `spin_test` missions and
early-dump turns.

## Test Spin in Gazebo

From the Jazzy dev container, start the simulation:

```bash
./deploy.sh robot_backend:=gazebo
```

After the robot has spawned, run from a second terminal in the same container:

```bash
source setup_terminal.sh
ros2 service call /robot_state/estop std_srvs/srv/SetBool '{data: false}'
ros2 action send_goal /manage_robot autonomy_msgs/action/ManageRobot \
  '{operation: 3, machine_name: spin_test, time_limit_sec: 20.0}' --feedback
```

In clear space, expect a counterclockwise turn of about 90 degrees with zero
commanded forward velocity at a constant 0.4 rad/s yaw command, followed by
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

The `raise_arms` stub uses `robot_action_interfaces` for its message contract,
rejects every goal, and has no command publishers or sensor subscriptions.

In the ROS 2 Jazzy dev container, build and start the stub from the workspace
root on an isolated ROS domain:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to robot_actions
source install/local_setup.bash
ROS_DOMAIN_ID=57 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ros2 run robot_actions raise_arms
```

In a second container terminal, from the same workspace root:

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ROS_DOMAIN_ID=57 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  ros2 action send_goal /raise_arms robot_action_interfaces/action/RaiseArms \
  '{index: 0, target_position: 0.6}'
```

Expect `Goal rejected`. This smoke test needs neither Gazebo nor robot hardware.
