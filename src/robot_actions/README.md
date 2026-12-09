# robot_actions

This package hosts ROS 2 action servers for robot-specific operations. The
`raise_arms` executable advertises `/raise_arms` with the
`robot_action_interfaces/action/RaiseArms` type. The stub rejects every goal
and has no command publishers or sensor subscriptions.

The server uses `rclpy` for the action lifecycle and
`robot_action_interfaces` for the shared goal, result, and feedback types.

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
