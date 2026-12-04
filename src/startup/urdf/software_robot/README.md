# Bruno / software_robot

`startup/launch.py` loads `urdf/software_robot/urdf/software_robot.urdf.xacro`
by default. The wrapper adds the existing camera, RGB-D, LiDAR/IMU topics and
ros2_control interfaces to `software_robot_assembly.urdf`. `robot_model` also
selects the `front_loader` and `ground_drum` CAD exports with corrected mesh
paths; their joint definitions are unchanged. Remaining Gazebo import fixes and controller/sensor integration remain separate steps. There is
no legacy `robot` selection.

## Mechanical conventions

- Blue is front. CAD `frame_assembly` +Y maps to `base_link` +X.
- Each arm has its own bounded revolute joint. Positive velocity raises it.
  Zero preserves the raised CAD pose; the simulated limits remain -1.2 to 0.2 rad.
- Both barrels on an arm are visuals/collisions of one rigid drum link. They
  rotate together, with one velocity command for the pair. The opposite arm's
  drum pair is independent.
- Camera brackets, LiDAR, motor housings, and actuator mounting brackets are
  rigid chassis children. Sensor extrinsics are CAD-informed simulation estimates.
- The linear actuator shells move rigidly with their arm. Extension, pivot
  linkage, and cylinder forces are not simulated in this first model.
- Collisions use boxes and cylinders, while visuals use the original GLTF meshes.
  The estimated body mass is 30 kg, wheels 1.1 kg each, arms 1.5 kg each, and
  drum pairs 3 kg each. These are simulation estimates rather than measured values.
- Wheel radius is 0.16894 m, measured from mesh vertices. Track is 0.5334 m
  between tire centers; wheelbase is 0.4826 m. Tire-center joints account for the
  0.0762 m tire width rather than using the CAD export's inner-face pivots.

## Controller contract to review

`config/controllers.yaml` uses the existing controllers and topic names:

| Controller | Joints / order | Interface |
| --- | --- | --- |
| `base_controller` | Left: front-left, rear-left; right: front-right, rear-right | Wheel velocity |
| `arm_drum_controller` | `front_arm_joint`, `rear_arm_joint`, `front_drum_joint`, `rear_drum_joint` | Four joint velocities |
| `joint_state_broadcaster` | All eight moving joints | Position, velocity, effort |

All command values for `arm_drum_controller` are rad/s, not linear actuator
extension. The existing normalized actuator feedback approximation uses arm
angles and the same -1.2/0.2 rad endpoints. Primitive collisions and joint limits
can prevent an arm from reaching its lower limit against solid terrain.

## Test in the development container

Start with a headless run because WSLg previously crashed while starting GUI
windows. Stop the prior simulation before launching a new one.

```bash
colcon build --packages-select startup --symlink-install
source setup_terminal.sh
python3 -m pytest src/startup/test/test_software_robot.py src/startup/test/test_sim_gui_launch.py -q
./gazebo_deploy.sh no_gui:=true enable_lidar:=true
```

In a second container terminal:

```bash
source setup_terminal.sh
ros2 control list_controllers
ros2 topic echo /joint_states --once
```

Expected: `joint_state_broadcaster`, `base_controller`, and
`arm_drum_controller` are active; joint states contain the eight names above.

Check each sensor topic separately, using Ctrl+C between rate checks:

```bash
ros2 topic hz /rgbd_blue/color/image_raw --qos-reliability best_effort
ros2 topic hz /rgbd_orange/color/image_raw --qos-reliability best_effort
ros2 topic hz /unilidar/cloud --qos-reliability best_effort
```

To inspect the CAD visually after the headless test, stop the launch and rerun
without `no_gui:=true`. An orange arm command should leave the blue arm still,
and spinning one side should rotate both barrels on that side together. The
camera brackets and LiDAR must stay attached to the chassis as either arm moves.

For an isolated mechanism check in simulation, keep the robot out of navigation
mode and select the otherwise idle stop input of the arm/drum mux. This prevents
teleop's zero commands from overwriting the test commands:

```bash
ros2 service call /arm_drum_mux/select topic_tools_interfaces/srv/MuxSelect "{topic: '/arm_drum_control/stop'}"
ros2 topic pub -r 10 /arm_drum_control/stop std_msgs/msg/Float64MultiArray "{data: [-0.2, 0.0, 0.0, 0.0]}"
# Once movement is visible, press Ctrl+C, then send zero:
ros2 topic pub --once /arm_drum_control/stop std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"
```

Software rendering can run slower than real time; use joint states to confirm
movement. Expected: only the blue/front arm lowers, then stops. Repeat with the nonzero
value in slot 2 to lower the orange/rear arm, or slot 3/4 to spin a drum pair.
Send the all-zero message after every check; do not rely on a controller watchdog.
Observe `/joint_states` while testing. Restore teleop selection afterward:

```bash
ros2 service call /arm_drum_mux/select topic_tools_interfaces/srv/MuxSelect "{topic: '/arm_drum_control/teleop'}"
```
