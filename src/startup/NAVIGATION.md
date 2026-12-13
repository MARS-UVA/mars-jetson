# Optional Nav2 navigation

Nav2 plans and follows goals on RTAB-Map's occupancy grid. The current integrated
launch supports Gazebo with RGB-D and LiDAR enabled. Navigation is disabled by
default; starting Nav2 does not automatically select navigation as the driving mode.

## Start and send a goal

Run from the workspace root in the ROS 2 Jazzy development container. Dependencies
are declared in `package.xml` and installed through `rosdep`, rather than a separate
Dockerfile navigation-install block. Initialize the required source submodules
before resolving workspace dependencies and building, including the interface
submodule that defines `RobotState.NAVIGATION`.

```bash
./deploy.sh robot_backend:=gazebo enable_rtabmap:=true enable_nav2:=true
```

The deploy script builds the workspace and sources its overlay. The launch requires
`enable_rtabmap`, `enable_rgbd`, and `enable_lidar` to be true when navigation is
enabled. Enabling RTAB-Map supplies the latter two defaults. Hardware/serial Nav2
startup is not integrated yet.

The main startup launch includes `robot_navigation/launch/navigation.launch.py` when
`enable_nav2:=true`. For Gazebo, you can also run
`./gazebo_deploy.sh enable_rtabmap:=true enable_nav2:=true`.

To run without simulation windows, add `no_gui:=true`:

```bash
./deploy.sh robot_backend:=gazebo enable_rtabmap:=true enable_nav2:=true no_gui:=true
```

This suppresses Gazebo's GUI, both RViz windows, and RTAB-Map's viewer. The
simulator server, sensors, mapping, and navigation still run; Gazebo uses
headless rendering for its simulated cameras and LiDAR. To keep only the
navigation view, also pass `enable_nav_view:=true`. To hide just the navigation
view while keeping the other windows, pass `enable_nav_view:=false` without
`no_gui:=true`. GUI behavior is unchanged when neither option is supplied.

In another container terminal, use the same middleware and workspace overlay:

```bash
source setup_terminal.sh
ros2 topic pub --once /robot_state/toggle std_msgs/msg/UInt8 '{data: 4}'
```

In RViz, wait for the map and costmaps, then use **Navigation2 Goal** to click a
destination and drag its heading. The **Navigation 2** panel reports progress and
provides action cancellation. The fixed frame is `map`. The configuration displays
the planned path, both costmaps, and both planning footprints; sensor-cloud and TF
displays can be enabled for debugging.

Cancel the active goal in the panel before returning to teleop:

```bash
ros2 topic pub --once /robot_state/toggle std_msgs/msg/UInt8 '{data: 0}'
```

Mode switching currently changes the mux selection only. It does not cancel Nav2
or dig/dump actions. An action can continue running while deselected, and selecting
its source again can resume forwarding its commands. Do not treat a mode change
as action cancellation.

The existing mode values remain TELEOP=0, DIG=1, DUMP=2, ESTOP=3; NAVIGATION=4.
The existing ESTOP toggle behavior is also preserved: requesting 3 from another
mode enters ESTOP, while requesting 3 again returns to TELEOP. An independent stop
lock and cancellation on transitions remain future work.

## Topic and transform ownership

| Interface | Owner / consumer |
| --- | --- |
| `map -> odom` | RTAB-Map graph correction using AprilTag landmarks |
| `odom -> base_link` | Gazebo ground-truth odometry at 50 Hz |
| Base-to-sensor/joint transforms | Robot state publisher using the robot description and joint states |
| `/rtabmap/map` | RTAB-Map occupancy grid; global costmap static layer subscribes |
| `/ground_truth/odom` | Current integrated Nav2 odometry input, expected `nav_msgs/msg/Odometry` |
| `/rgbd_blue/points`, `/rgbd_orange/points` | Independent `PointCloud2` observations for the local voxel layer |
| `/unilidar/cloud_filtered` | LiDAR `PointCloud2` input for RTAB-Map occupancy mapping |
| `/cmd_vel/navigation_raw` | Controller and recovery behaviors publish; velocity smoother subscribes |
| `/cmd_vel/navigation` | Velocity smoother publishes final `geometry_msgs/msg/Twist`; base-command mux subscribes |
| `/cmd_vel` | Mux-selected teleop, dig/dump, or navigation output |
| `/base_controller/cmd_vel` | Twist stamper output to the Gazebo base controller |
| `/arm_drum_control/stop` | State controller publishes four zero velocities at 20 Hz during navigation |
| `/arm_drum_controller/commands` | Arm/drum mux output to the Gazebo joint velocity controller |
| `/robot_state/toggle` | Mode requests as `std_msgs/msg/UInt8` |
| `/robot_state` | State controller publishes the selected `RobotState` with transient-local durability |

RTAB-Map's accumulated `/rtabmap/cloud_map` is a 3D cloud, not the occupancy grid
used by the global costmap. Confirm `/rtabmap/map` publication and QoS at runtime.
The drive controller has `enable_odom_tf: false`; keep one publisher for each TF
edge. This navigation launch starts neither AMCL nor a map server.

`robot_navigation/launch/navigation.launch.py` starts the controller, planner, smoother,
behavior, BT navigator, and velocity smoother servers plus their lifecycle
manager. Both controller and
recovery velocities pass through the same velocity smoother and mux. The launch
does not start a collision monitor, route server, docking server, or waypoint follower.
Both the integrated and standalone launches default to `global_planner:=smac`
and `controller:=rpp`. To try the previous combination, run

```bash
./gazebo_nav_deploy.sh global_planner:=smoothed_lazy_theta_star controller:=pnt
```

The configuration uses `/odom` as a placeholder parameter value. The navigation
launch rewrites each `odom_topic` to `/ground_truth/odom` for the integrated launch;
it does not create a new `/odom` publisher. The standalone launch accepts
`odom_topic`, `config_dir`, `use_sim_time`, `autostart`, and `enable_local_lidar`,
assuming that its caller already provides map, TF, sensors, and command selection.
Avoid starting a second
Nav2 instance alongside the integrated launch.

During navigation, arms and drums are held at zero through their mux. Recovery
using the arms/drums to unbeach the robot needs an explicit future command source
or recovery mode. The serial controller currently subscribes to `/arm_drum_control`,
which differs from the mux output above; serial arm/drum routing was not changed
by this integration.

## Configuration and tuning assumptions

Edit the split YAML files in [robot_navigation/config](../robot_navigation/config) for
planning, controller, costmaps, behaviors, and both smoothers. See the
[package guide](../robot_navigation/README.md) for the file layout and launch arguments.
[navigation.rviz](../robot_navigation/rviz/navigation.rviz) defines the navigation view.

- **Global planner.** Smac Hybrid-A* uses Reeds-Shepp paths with forward and
  reverse segments, a 0.40 m minimum turning radius and 72 heading bins.
  The other planner choices are `theta_star` and `smoothed_lazy_theta_star`.
- **Controller.** Regulated Pure Pursuit (RPP) follows reverse segments with
  `allow_reversing: true`. In-place heading rotation is disabled. Use
  `controller:=rpp_rotate` for a rotation shim that handles final alignment.
- **Goal and progress.** Goal tolerances are 0.20 m and 0.20 rad. The progress
  checker requires 0.15 m of movement within 20 seconds.
- **Robot dimensions.** The Gazebo collision geometry spans about 0.711 m
  across the drums and up to 1.615 m end to end over the arm travel. Both
  costmaps use a 1.66 × 0.74 m rectangle with 0.03 m padding on each side.
  The padded footprint extends 0.86 m forward and backward and 0.40 m to
  either side of `base_link`. Verify physical dimensions before hardware use.
- **Mapping body filter:** LiDAR occupancy grids exclude returns within the
  unpadded 1.80 m (base X) by 0.76 m (base Y) robot envelope, from frame Z=0
  to 0.50 m. The height is an initial simulation setting; inspect classified
  obstacle clouds to verify coverage.
  Start a fresh mapping database when evaluating it: saved local grids retain
  their previous classification.
- **Local obstacles:** A rolling 6 x 6 m voxel costmap runs at 10 Hz with 0.05 m
  horizontal resolution. Blue and orange RGB-D clouds are independent observation
  sources; no camera stitching or synchronization is required for these costmap
  inputs. LiDAR feeds RTAB-Map and optionally the local costmap with
  `enable_local_lidar:=true`. The cameras face the blue and orange ends, providing front/rear depth
  observations in the blue-forward base frame.
- **Filtering:** Gazebo ground-truth `odom` uses world coordinates, where flat
  ground is z=0. Obstacle returns must be between 0.05 and 1.45 m. The voxel grid spans
  -0.10 to 1.50 m. These are fixed-frame height limits, not optical-frame depth;
  verify them against actual TF and point clouds. A height cutoff alone does not
  segment ground on slopes.
- **Mapping ground classification:** With simulated LiDAR enabled, RTAB-Map
  builds occupancy grids using height passthrough instead of surface normals
  (`Grid/NormalsSegmentation=false`). `Grid/MaxGroundHeight=-0.08` classifies
  points at or below Z = -0.08 m as ground in the gravity-aligned robot frame
  (`Grid/MapFrameProjection=false`, `Grid/GroundIsObstacle=false`). The wheel
  radius (0.1778 m) minus axle height (0.0508 m) puts the flat arena floor
  at Z = -0.127 m. The cutoff is 4.7 cm above that floor so low rocks can
  register as obstacles. Existing saved local grids must be
  rebuilt or a fresh database used to evaluate the new classification.
- **Observation ranges:** All sources mark to 2.5 m and clear to 3.0 m. Minimum
  ranges are 0.10 m for both RGB-D cameras. The expected-update interval
  is 0.5 seconds, so both cameras must remain available for a current local costmap.
- **Inflation.** Both costmaps use a 1.0 m radius. The global costmap uses
  `cost_scaling_factor: 2.0` so costs decay more slowly around rocks. Smac
  uses `cost_penalty: 4.0` to favor routes with more clearance. The local
  costmap's `cost_scaling_factor` and RPP's `inflation_cost_scaling_factor`
  stay matched at 9.5 for obstacle speed regulation.

Gazebo navigation starts a fresh RTAB-Map database on each launch. Ground-truth
odometry supplies relative motion. ICP, proximity matching and visual loop
closures are disabled. AprilTag corrections can still move `map -> odom`.
`rtabmap_sync:=true`
feeds synchronized camera streams to RTAB-Map; it does not alter Nav2's independent
point-cloud observations.

## Simulation checks to run

Runtime verification is pending and is performed by the operator. From another
terminal sourced with `setup_terminal.sh`, inspect the interfaces before sending
goals:

```bash
ros2 topic info /rtabmap/map --verbose
ros2 topic echo /ground_truth/odom --once
ros2 run tf2_ros tf2_echo map base_link
ros2 topic hz /rgbd_blue/points --qos-reliability best_effort
ros2 topic hz /rgbd_orange/points --qos-reliability best_effort
ros2 topic hz /unilidar/cloud --qos-reliability best_effort
ros2 lifecycle get /controller_server
ros2 lifecycle get /planner_server
ros2 lifecycle get /bt_navigator
ros2 lifecycle get /velocity_smoother
ros2 topic info /cmd_vel/navigation --verbose
ros2 topic info /base_controller/cmd_vel --verbose
```

Confirm the map is `nav_msgs/msg/OccupancyGrid`, TF is connected without duplicate
publishers, and odometry contains measured velocities expressed in the base child
frame with current timestamps. Confirm navigation publishes `Twist` and the
base controller accepts the twist stamper's output type. In RViz, check that
ground does not become an obstacle, real obstacles mark and clear appropriately,
and footprints enclose the robot.

Then test a short unobstructed goal, turning, an obstructed path, cancellation,
and mode switching. Observe `/cmd_vel/navigation`, `/cmd_vel`, and arm/drum output
to confirm command selection. Check that navigation does not move the robot when
another mode is selected and that arms/drums remain stopped in navigation. Test
stopping and re-entry explicitly; cancellation and retained-command handling are
not automatically managed by mode transitions in this version.

Reference: [adding a separate Nav2 smoother](https://docs.nav2.org/jazzy/tutorials/general_tutorials/adding_smoother/adding_smoother/).

## Front convention

Blue is the default navigation front. `base_link` is centered at the CAD origin,
with +X toward the blue drums, +Y left, and +Z up. The fixed joint from `base_link`
to `frame_assembly` has yaw +pi/2, because blue is CAD -Y. RTAB-Map and wheel
odometry use `base_link`; Nav2 footprints are expressed in those axes.
Gazebo subtracts that fixed joint yaw from the original CAD spawn yaw so the
physical robot retains its original orientation in the arena. UI teleop
reversal remains owned by the UI. Selecting orange during a run is not implemented
by this fixed convention; it will need coordinated logical-frame, velocity,
footprint, and navigation-goal handling rather than rotating the odometry frame.
Use a fresh mapping database after changing the odometry base convention.
