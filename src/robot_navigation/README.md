# Robot navigation configuration

This package owns the robot's Nav2 servers, configuration, RViz view, and optional
simulation LiDAR filter. It expects map, TF, odometry, sensor clouds, and command
selection to be supplied by the caller. It starts neither a simulator nor a map
server or localization system.

Build and launch in a sourced ROS 2 Jazzy workspace:

```bash
colcon build --symlink-install --packages-up-to robot_navigation
source install/setup.bash
ros2 launch robot_navigation navigation.launch.py use_sim_time:=true
```

The main `startup` launch includes this package when `enable_nav2:=true` and
selects its RViz configuration. To build and run the integrated simulation:

```bash
./deploy.sh robot_backend:=gazebo enable_rtabmap:=true enable_nav2:=true
```

`deploy.sh` forwards its arguments to the startup launch. `robot_backend:=gazebo`
selects simulation; `enable_rtabmap:=true` supplies mapping and defaults both
RGB-D and LiDAR sensors to enabled. Navigation remains disabled by default.
Add `enable_local_lidar:=true` to use the simulation LiDAR filter for local
obstacles. Start only one Nav2 instance.

Add `no_gui:=true` to disable all simulation windows (Gazebo, both RViz views,
and RTAB-Map's viewer). Add `enable_nav_view:=true` as well to show only the
navigation RViz view. `enable_nav_view:=false` hides that view while leaving
the other windows enabled. These options belong to the main startup launch;
the standalone navigation launch starts no GUI.

| File | Parameters |
| --- | --- |
| `config/planner.yaml` | Smac Hybrid-A* (default), Theta* and Smoothed Lazy Theta* settings |
| `config/controller.yaml` | Controller server, progress checker, goal checker |
| `config/controller_mppi.yaml` | MPPI `FollowPath` plugin only (`controller:=mppi`) |
| `config/controller_rpp.yaml` | Rotation shim with Regulated Pure Pursuit (`controller:=rpp`, default) |
| `config/controller_pnt.yaml` | Point-and-turn `FollowPath` plugin only (`controller:=pnt`); see `src/point_and_turn_controller` |
| `config/global_costmap.yaml` | RTAB-Map static layer and global inflation |
| `config/local_costmap.yaml` | Local voxel/inflation layers and simulation LiDAR filter |
| `config/bt_navigator.yaml` | NavigateToPose and NavigateThroughPoses navigators |
| `config/behaviors.yaml` | Spin, backup, drive-on-heading, and wait |
| `config/smoothers.yaml` | Path smoother server and velocity smoother |
| `rviz/navigation.rviz` | Navigation view used by the simulation integration |

The planner receives its server parameters and the global costmap file. The
controller server loads `controller.yaml`, then the selected
`controller_<name>.yaml`, then `local_costmap.yaml`. The checkers live in
`controller.yaml`, so every controller is held to the same goal and progress
tolerances. Keep the
costmaps' nested ROS node namespaces when editing these files.

## Local obstacle heights

On `serial` and `canivore`, the local voxel layer marks and clears obstacles
from `/rgbd_blue/points_filtered` and `/rgbd_orange/points_filtered`
(`sensor_msgs/msg/PointCloud2`). Both streams come from the
[hardware camera filters](../startup/README.md#hardware-obstacle-mapping).
Gazebo and mock retain the `rgbd/points` topics under each camera namespace.

With hardware Nav2 active, run `ros2 node info /local_costmap/local_costmap`
and check for both filtered subscriptions. To check topic selection offline,
run `python3 -m pytest -q src/robot_navigation/test/test_navigation_launch.py -k camera_cloud_sources`
in a sourced workspace.

The hardware launch forwards `robot_backend` to Nav2. For `serial` and `canivore`,
the local voxel grid starts at Z = −0.15 m in `odom`. Both RGB-D cameras, optional
LiDAR and the voxel layer accept points starting at −0.08 m, about 4.7 cm above
the nominal floor. This assumes a level start and stable vertical odometry.
Gazebo and standalone launches default to a 0.05 m minimum above Z = 0.

After building and sourcing the workspace, run
`python3 -m pytest -q src/robot_navigation/test/test_navigation_launch.py -k obstacle_heights`.
Expect eight passes. During a hardware test, check `/local_costmap/costmap` in RViz
for a clear floor and a marked 17 cm pipe within camera range outside the footprint.

## Launch arguments

- `config_dir`: directory holding the YAML files in the table above; defaults
  to this package's installed `config` directory.
- `controller` selects `rpp` (default), `mppi` or `pnt`.
  The default uses the rotation shim for path entry and final alignment.
  RPP tracks forward and reverse segments at up to 0.80 m/s. It uses a
  fixed 0.25 m lookahead to follow bends more closely. This distance also
  limits how far RPP projects the commanded arc for collision checks.
  The lookahead does not guarantee a maximum lateral error.
  `pnt` rotates in
  place to face each path corner and then drives straight to it, so it never
  curves through a turn; it also turns to the goal heading and backs up the
  planner's reverse segments. The plugin is always named
  `FollowPath`, so the behavior trees are unchanged. The startup launch
  declares the same default and forwards the argument, for example
  `./deploy.sh ... enable_nav2:=true controller:=mppi`.
- `use_sim_time`: defaults to `false`; rewritten across all loaded configurations.
- `global_planner` selects `smac` (default), `smoothed_lazy_theta_star`, or
  `theta_star`. Smac uses Reeds-Shepp paths with `reverse_penalty: 1.0` so
  it can plan either direction without charging extra for backing up.
  The global costmap uses `cost_scaling_factor: 2.0` across a 1.0 m inflation
  radius. Smac's `cost_penalty: 4.0` favors routes with more clearance.
  `theta_star` requires the `nav2_theta_star_planner` package.
- `odom_topic`: defaults to `/ground_truth/odom`; replaces the `/odom` placeholders.
- `autostart`: defaults to `true` for the six managed Nav2 servers.
- `enable_local_lidar`: defaults to `false`. When enabled, starts
  `navigation_cloud_filter` and adds its output to local obstacle observations.
  Filter parameters live in `local_costmap.yaml` and assume the simulation's
  flat floor and robot geometry.

The controller and behaviors publish `/cmd_vel/navigation_raw`. The velocity
smoother publishes `/cmd_vel/navigation` for the robot's command mux. The path
smoother remains configured separately; calling it requires a `SmoothPath` step
in a behavior tree.

Mission sequencing (for example, navigate, dig, navigate, dump) can call the Nav2
navigation actions from a separate autonomy package. Replacing the geometric
path planner later can be configured independently in `planner.yaml`.

## Path commitment

The [NavigateToPose tree](behavior_trees/navigate_to_pose_with_replanning_and_recovery.xml)
computes a fresh path at the start of each run. While driving, it checks
the remaining path at 1 Hz using Nav2's `IsPathValid` condition and
`/is_path_valid` service (`nav2_msgs/srv/IsPathValid`). The controller follows
the same path while the goal is unchanged and the global costmap still
allows it. Changes to soft inflation costs alone won't switch routes.

A changed goal, a blocked path or a validation timeout triggers planning.
If controller recovery clears the local costmap, the tree computes a fresh
path before retrying the controller. This also applies to goals forwarded
by `/navigate_to_region`. RPP computes commands and checks for local collisions
at 30 Hz. The shared velocity smoother publishes at 20 Hz.
If the obstacle only appears on the local costmap, the global planner may
choose the same route again.

To check the behavior in Gazebo, start the rocky arena from the workspace
root and monitor new global plans in a second sourced terminal.

```bash
./gazebo_nav_deploy.sh choose_sim_map:=arena_nasa_copy2.world
```

```bash
source setup_terminal.sh
ros2 topic echo /plan --field header
```

Run [BrunoOneCycle](../robot_super_intelligence/README.md#brunoonecycle-in-gazebo)
and watch the path in RViz. Expect one plan for a clear approach instead of
a new plan every second. When a newly mapped rock blocks the remaining
path, expect a new plan around it if a route exists.

## Navigate to a region

The navigation launch starts `/navigate_to_region`
(`robot_action_interfaces/action/NavigateToRegion`). Use it when the caller
can accept a range of arrival poses. Each goal supplies a target and its
own tolerances. Standard RViz goals still use `/navigate_to_pose`.

The server checks the latest TF pose of `base_link` in the target frame.
Use a fixed frame such as `map`. Both absolute position errors must be within
the supplied X and Y limits in meters. The axes follow the frame even if the
target is rotated. Set `require_heading: true` to also check the shortest yaw
error against `yaw` in radians. Supply a unit quaternion even when heading
is optional because Nav2 still plans to the requested pose.

If the robot is already inside, the action succeeds immediately. Otherwise
the server forwards the nominal target to Nav2 and checks the region at
20 Hz, publishing `current_pose` feedback. On entry it cancels its Nav2 goal,
waits for a terminal result and checks the pose again. Canceling the region
goal also cancels the underlying navigation. Use one navigation client at
a time. The server rejects concurrent region requests and invalid goals.

The result includes `success` and an `outcome` string. A completed request
returns `SUCCEEDED` or `CANCELED`. Failures include `FRAME_UNAVAILABLE` for
missing or stale TF (over 0.5 s), `SERVER_UNAVAILABLE`, `GOAL_REJECTED`,
`NO_VALID_PATH`, `NO_VALID_CONTROL`, `FAILED_TO_MAKE_PROGRESS`,
`NAVIGATION_FAILED` and `OUTSIDE_REGION`. The last means Nav2 finished
outside the requested limits. Nav2's own tolerances still apply internally.
Choose a reachable target because the server does not search for other
destinations within the rectangle.

### Check the region server

Run the package tests in the Jazzy development container. These use a
private Nav2 stand-in and synthetic transforms and need no simulator or hardware.

```bash
source setup_terminal.sh
colcon build --symlink-install --packages-up-to robot_navigation
source setup_terminal.sh
colcon test --packages-select robot_navigation
colcon test-result --test-result-base build/robot_navigation --verbose
```

Expect zero failures. For a Gazebo check, launch `./gazebo_nav_deploy.sh`
and wait for localization. In another sourced terminal with no active goal,
send a region covering the NASA arena to check arrival at the current pose.

```bash
ros2 action send_goal /navigate_to_region robot_action_interfaces/action/NavigateToRegion \
  '{target_pose: {header: {frame_id: map}, pose: {position: {x: 3.44, y: 2.5}, orientation: {w: 1.0}}}, tolerance: {x: 3.44, y: 2.5, require_heading: false}}' --feedback
```

With the robot inside the arena, expect `SUCCEEDED` without a new Nav2 path.
This action does not select a command source or change robot mode.

## Arena markers

The navigation launch defaults to `arena_name:=ARENA_NASA`. A nonempty
`arena_name` enables four fixed region outlines and labels on `/arena/markers`
and starts `berm_danger`. Each region uses its name as the marker namespace.
The state manager reads the `Construction zone` LINE_STRIP polygon from this topic.
In RViz, set the fixed frame to `map` and add a MarkerArray display for that topic.
Enable an arena on the navigation launch, or run only the visualization node:

```bash
ros2 launch robot_navigation navigation.launch.py arena_name:=ARENA_NASA
ros2 run robot_navigation arena_markers_node --ros-args -p arena_name:=ARENA_NASA
```

For the 12 ft × 12 ft practice arena, pass `arena_name:=ARENA_12X12` to
the launch command. To preview the markers alone in RViz, run

```bash
ros2 run robot_navigation arena_markers_node --ros-args -p arena_name:=ARENA_12X12
```

The outlines should span 0 to 3.6576 m on both map axes. Each axis scales
independently from the NASA layout, including the berm mask and both approach
positions. Headings stay fixed. On hardware, the startup launch's automatic
AprilTag prior places tag 1 at (0, 0, 0.25) m facing +X for this arena.
Gazebo keeps the selected world's prior. Bruno's fixed entry target
at Y = 0.90 m lies just outside the scaled berm (upper edge Y ≈ 0.88 m).
Verify the physical layout before using one-cycle autonomy.

Add arena entries in `scripts/arena_configs.py` using zone vertices in meters,
plus the berm center and dimensions. The initial berm placement is approximate
and centered within the construction zone. Arena selection is read at startup.

To enable markers through the regular startup launch:

```bash
ros2 launch startup launch.py robot_backend:=gazebo enable_rtabmap:=true enable_nav2:=true arena_name:=ARENA_NASA
```

The startup launch forwards `arena_name` when `enable_nav2:=true`. Set the
arena name to an empty string to disable both the markers and berm mask.
Both RViz configurations include an Arena regions display. Navigation RViz uses
fixed frame `map`; the regular view keeps its existing fixed frame.

### Set the berm obstacle

`berm_danger` enables the keepout when it first receives a `Berm` line strip
in `map` on `/arena/markers` (`visualization_msgs/msg/MarkerArray`). It publishes
`/berm_filter_info` (`nav2_msgs/msg/CostmapFilterInfo`) and `/berm_mask`
(`nav_msgs/msg/OccupancyGrid`) with transient local durability so both Nav2
costmaps can pick up the latest mask when they start.

The mask initially covers just the berm. Once `/rtabmap/map`
(`nav_msgs/msg/OccupancyGrid`, transient local) arrives, the mask matches
the global map's dimensions, origin and resolution. This lets Nav2 refresh
the berm when the service changes it, even if the robot is stationary and
no further map arrives. Mask cells outside the berm are `-1` so Nav2 ignores
them. A map resize or origin change preserves the requested obstacle state.

Use `/SetBermObstacle` (`std_srvs/srv/SetBool`) in place of the old toggle
service. Repeating a request leaves the obstacle in the requested state.
Before the first valid outline, the service returns `success: false`.
Afterwards, success confirms the mask state. Each costmap applies it on
its own update cycle. Disabling the mask leaves sensor obstacles intact.

Both costmaps load `KeepoutFilter` in the `plugins` list immediately before
`InflationLayer`. Nav2 runs the separate `filters` list after inflation,
which would leave the berm without clearance costs. The enabled berm uses
the same 1.0 m inflation radius as other obstacles. The global costmap's
scaling factor is 2.0 and the local costmap's is 9.5. The mask itself
contains only the berm outline and its interior.

For a stationary Gazebo check, run `./gazebo_nav_deploy.sh`. In RViz, add a
Map display for `/berm_mask` with transient local durability. The rectangle
starts occupied. Run the following in another Jazzy container terminal,
checking the mask and global costmap after each request.

```bash
source setup_terminal.sh
ros2 service call /SetBermObstacle std_srvs/srv/SetBool '{data: false}'
ros2 service call /SetBermObstacle std_srvs/srv/SetBool '{data: true}'
```

Expect the berm cells in `/berm_mask` to change from 100 to 0 and back to 100.
In `/global_costmap/costmap` and `/local_costmap/costmap`, check that the
costs around the berm disappear and return with it. The local map must
cover the berm for this check. Obstacles detected in the same area retain
their own costs, and the arena outline stays visible in both states.

## Test final heading alignment

To test final heading alignment in Gazebo, launch from the workspace root
in the Jazzy dev container with the dependencies in `package.xml` installed.

```bash
./deploy.sh robot_backend:=gazebo enable_rtabmap:=true enable_nav2:=true
```

In navigation mode, send an RViz goal in open space with a heading different
from the approach direction. Once within the goal's XY tolerance, expect the
rover to turn in place and report success after it reaches the requested yaw.
The rotation shim targets up to 2.1 rad/s with 3.6 rad/s² angular acceleration.
It limits angular acceleration using its previous command. It still uses the
robot's measured heading to decide when to finish turning. Short turns may
finish before reaching the target speed.

To check the turn during a traverse, record the raw navigation command,
the command sent to the drivetrain, and corrected odometry. Compare the
angular ramp and measured turn rate during the initial alignment.

```bash
ros2 bag record --topics /cmd_vel/navigation_raw /base_controller/cmd_vel /odom_corrected
```

RPP follows curved paths through corners. To check reverse tracking, place
a goal directly behind the rover in open space with the same heading. Expect
the rover to back up when Smac plans a reverse segment.

To check RPP speed in Gazebo, monitor the smoothed navigation commands
in a second terminal during a long, clear straight segment in each direction.

```bash
source setup_terminal.sh
ros2 topic echo /cmd_vel/navigation --field linear.x
```

Expect up to 0.80 m/s forward and −0.80 m/s in reverse. RPP can slow down
near obstacles, on bends and when approaching the goal.
