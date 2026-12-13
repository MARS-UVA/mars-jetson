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
| `config/controller_rpp.yaml` | Regulated Pure Pursuit `FollowPath` plugin only (`controller:=rpp`, default) |
| `config/controller_rpp_rotate.yaml` | Rotation Shim overlay for RPP (`controller:=rpp_rotate`) |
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

Launch arguments:

- `config_dir`: directory holding the YAML files in the table above; defaults
  to this package's installed `config` directory. `rpp_rotate` needs both the
  RPP file and its Rotation Shim overlay.
- `controller`: `rpp` (default), `rpp_rotate`, `mppi` or `pnt`.
  `rpp_rotate` adds heading alignment at path entry and at the goal, while
  RPP still tracks reverse segments. `pnt` rotates in
  place to face each path corner and then drives straight to it, so it never
  curves through a turn; it also turns to the goal heading and backs up the
  planner's reverse segments. The plugin is always named
  `FollowPath`, so the behavior trees are unchanged. The startup launch
  declares the same default and forwards the argument, for example
  `./deploy.sh ... enable_nav2:=true controller:=mppi`. See
  [Known limitations](#known-limitations) for how RPP behaves with the current
  planner.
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
in a behavior tree. This extraction preserves the current default trees and
planner/controller tuning.

Mission sequencing (for example, navigate, dig, navigate, dump) can call the Nav2
navigation actions from a separate autonomy package. Replacing the geometric
path planner later can be configured independently in `planner.yaml`.

## Arena markers

Arena markers are disabled by default so navigation can run outside the arena.
Providing a nonempty `arena_name` enables four fixed region outlines and labels
on `/arena/markers`. Each region uses its name as the marker namespace.
The state manager reads the `Construction zone` LINE_STRIP polygon from this topic.
In RViz, set the fixed frame to `map` and add a MarkerArray display for that topic.
Enable an arena on the navigation launch, or run only the visualization node:

```bash
ros2 launch robot_navigation navigation.launch.py arena_name:=ARENA_NASA
ros2 run robot_navigation arena_markers_node --ros-args -p arena_name:=ARENA_NASA
```

Add arena entries in `scripts/arena_configs.py` using zone vertices in meters,
plus the berm center and dimensions. The initial berm placement is approximate
and centered within the construction zone. Arena selection is read at startup.

To enable markers through the regular startup launch:

```bash
ros2 launch startup launch.py robot_backend:=gazebo enable_rtabmap:=true enable_nav2:=true arena_name:=ARENA_NASA
```

The startup launch forwards `arena_name` to navigation. Omitting it disables
markers; supplying it without `enable_nav2:=true` does not start the node.
Both RViz configurations include an Arena regions display. Navigation RViz uses
fixed frame `map`; the regular view keeps its existing fixed frame.

## Test final heading alignment

To test final heading alignment in Gazebo, launch from the workspace root
in the Jazzy dev container with the dependencies in `package.xml` installed.

```bash
./deploy.sh robot_backend:=gazebo enable_rtabmap:=true enable_nav2:=true controller:=rpp_rotate
```

In navigation mode, send an RViz goal in open space with a heading different
from the approach direction. Once within the goal's XY tolerance, expect the
rover to turn in place and report success after it reaches the requested yaw.
The rotation shim targets up to 2.1 rad/s with 3.6 rad/s² angular acceleration.
Short turns may finish before reaching that speed.

## Known limitations

- **RPP does not turn in place** (`controller:=rpp`, the default). Smac
  Hybrid-A* plans REEDS_SHEPP paths with reverse segments, so
  `controller_rpp.yaml` sets `allow_reversing: true`. RPP cannot combine that with
  `use_rotate_to_heading`, which is therefore off. As a result:
  - At sharp corners RPP curves through the turn, slowed by its curvature
    regulation, instead of stopping and rotating.
  - At the goal it does not rotate to the final heading. It reaches the
    shared 0.20 rad yaw tolerance only if it arrives already facing that
    way, which is likely on a path that ends along its last segment but not
    with an arbitrary goal orientation.
  - It also backs up whenever the lookahead point falls behind the robot.

  Revisit when the piecewise-linear global planner replaces Smac Hybrid-A*
  (see the TODO in `controller_rpp.yaml`). If that planner emits no reverse
  segments, restore the defaults: rotate-to-heading on, reversing off.
