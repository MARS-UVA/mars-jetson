# robot_actions

This package hosts ROS 2 action servers for robot-specific operations.

| Action | Type | Executable |
| --- | --- | --- |
| `/dig` | `autonomy_msgs/action/Dig` | `dig_node` |
| `/dump` | `autonomy_msgs/action/Dump` | `dump_node` |
| `/raise_arms` | `robot_action_interfaces/action/RaiseArms` | `raise_arms` |

Normal robot startup launches Dig and Dump. The servers use `rclpy` to run
their selected robot routines and send feedback. Dig reads `/position`
(`serial_msgs/msg/Position`) and Dump reads `/arm_control_mode`
(`robot_control_msgs/msg/ArmControlMode`). They publish `Twist` commands on
`/cmd_vel/dig` and `/cmd_vel/dump` and `Float64MultiArray` commands on
`/arm_drum_control/dig` and `/arm_drum_control/dump` for the manager's muxes.

Run `python3 -m pytest -q src/robot_actions/test` from a sourced, built Jazzy
workspace to check the routines and their action lifecycle with mocked ROS
objects. The tests run without Gazebo or hardware.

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
