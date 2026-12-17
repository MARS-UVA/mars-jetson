# Robot startup

For navigation goals on the RTAB-Map map, see [Optional Nav2 navigation](NAVIGATION.md).


## AprilTag corrections from either camera

`robot.launch.py` starts `apriltag_node` for blue and `apriltag_orange` for
orange. Both use `config/apriltag.yaml` and publish raw observations on
`/apriltag/detections`. Hardware and Gazebo route RTAB-Map's AprilTag input
to the gated `/detections` topic. The deprecated `tag_detections` input is
remapped to an unused private topic to prevent a second input path.

To anchor the map, show either camera a surveyed tag and
[open the gate](../robot_perception/README.md). The trigger duration controls
when new batches can start. Each batch needs 100 nonempty camera messages.

## Hardware L2 mount

On `canivore` and `serial`, the L2 hangs upside down. Looking down with blue
forward, the four mounting screws form a + and the cable outlet points 22.5°
right of blue. The cloud's +X axis points away from the outlet, giving 157.5°
yaw and 180° roll in `base_link`. The measured hardware height of 0.589 m
above the nominal floor places the L2 at Z = 0.5128 m relative to
`base_link`. Gazebo and mock retain Z = 0.55 m relative to `base_link`.
See the [Unitree mounting drawing](https://oss-global-cdn.unitree.com/static/Unitree%204D%20LiDAR%20L2%20User%20Manual.pdf#page=10)
and [IMU offset](../unilidar_sdk2/README.md#2-coordinate-system-definition).

The robot state publisher owns the fixed `unilidar_lidar` and `unilidar_imu`
frames on `/tf_static`. The Unitree driver's dynamic transforms are isolated
on `/unilidar/driver_tf`. The cloud and IMU topics are unchanged.

After building and sourcing the workspace, run
`python3 -m pytest -q src/startup/test/test_lidar_mount.py` without hardware.
Expect four passes. During hardware bringup, run
`ros2 run tf2_ros tf2_echo base_link unilidar_lidar` and check for a fixed
Z translation of 0.5128 m, roll of ±180°, pitch of 0° and yaw of 157.5°.
With the robot stationary, view `/unilidar/cloud` in RViz with fixed frame
`base_link`. Check that a target toward blue appears along +X and that a
level floor aligns with the wheel bottoms at Z = −0.0762 m. Verify that a
low obstacle outside the footprint remains visible on a fresh map.

## Hardware odometry

The hardware LiDAR launch starts stock Point-LIO and the
[odometry adapter](../robot_odometry/README.md). Before deploying, remove any
local sensor-to-base correction in Point-LIO's `src/laserMapping.cpp` and
rebuild `point_lio`. Applying the mount twice will give incorrect motion.

```bash
colcon build --symlink-install --packages-select point_lio robot_odometry startup
source setup_terminal.sh
python3 -m pytest -q src/startup/test/test_hardware_odometry.py
```

The test checks launch settings without starting drivers. During a coordinated
hardware run, start level and stationary with the normal hardware launch.
In a second sourced terminal, check the pipeline once the L2 is producing clouds.

```bash
ros2 topic echo /point_lio/odom --once --no-arr
ros2 topic info /odom_corrected --verbose
ros2 run tf2_ros tf2_echo odom base_link
```

Point-LIO publishes raw `point_lio_odom` to `unilidar_imu` motion on
`/point_lio/odom` and broadcasts its separate TF on `/point_lio/tf`.
The adapter should be the only publisher of `/odom_corrected` and the
`odom` to `base_link` transform on `/tf`. Both odometry topics use
`nav_msgs/msg/Odometry`. Check that the pose stays near the origin at rest,
blue-forward travel gives positive local X velocity, and a left turn increases yaw.

On hardware, Point-LIO defaults to the dual OAK-D IMU EKF. The raw L2
cloud still supplies the LiDAR observations. To compare with the original
IMU source, append `point_lio_imu:=l2` to the hardware launch command.

Check the fused IMU with the robot stationary before a coordinated turn test.
With both cameras streaming, expect steady output with near-zero angular
velocity and approximately 9.8 m/s² of acceleration magnitude.

```bash
source setup_terminal.sh
ros2 topic hz /imu/oak_fused
ros2 topic echo /imu/oak_fused --once
```

For replay or comparison, record both camera IMUs, the L2 cloud and IMU,
the fused output, and the fixed transforms during the same left and right
turns.

```bash
ros2 bag record --topics /rgbd_blue/imu/data /rgbd_orange/imu/data \
  /unilidar/cloud /unilidar/imu /imu/oak_fused /odom_corrected /joint_states /tf_static
```

## Hardware wheel radius

The physical base controller uses a 0.127 m wheel radius for the measured
10-inch wheels on `canivore` and `serial`. Its spawner loads
`config/controllers_hardware.yaml` after the shared controller parameters.
Gazebo uses the 0.1778 m radius in `config/controllers.yaml` to match its model.
After a hardware restart, verify the drive calibration with

```bash
ros2 param get /base_controller wheel_radius
```

Expect `0.127` on hardware. The hardware model uses the same radius.
With the modeled axle 0.0508 m above `base_link`, this places the nominal
floor 0.0762 m below `base_link`. Check that against a fresh level scan.

## Hardware OAK-D cameras

Both OAK-D cameras point 30° below horizontal on `canivore` and `serial`.
Their optical centers are 8 inches (0.2032 m) above the nominal floor,
or Z = 0.127 m in `base_link`.
The generated robot description uses 15° for Gazebo and mock. Expand
`urdf/robot/urdf/robot.urdf.xacro` to select the backend's camera tilt.

After restarting the hardware launch, check each transform in a sourced
terminal. Stop each command with Ctrl+C after the matrix appears.

```bash
ros2 run tf2_ros tf2_echo base_link rgbd_blue_rgb_camera_optical_frame
ros2 run tf2_ros tf2_echo base_link rgbd_orange_rgb_camera_optical_frame
```

The first three entries of the matrix's third column give the viewing
direction in `base_link`. Expect approximately `(0.866, 0, -0.500)` for blue
and `(-0.866, 0, -0.500)` for orange. On level ground, check both filtered
clouds in RViz for a flat floor in front of and behind the robot.

Both hardware cameras request 512×320 at 15 Hz for RGB and 30 Hz for the
left and right monochrome inputs and stereo depth. The settings live in
`config/oakd_params_blue.yaml` and
`config/oakd_params_orange.yaml`. Gazebo has separate camera settings.

Both cameras disable lazy publishing on RGB, left, right and stereo so
enabled streams can start without a diagnostic subscriber. This leaves
the choice of which topics to publish unchanged.

After restarting hardware with Nav2, first check the local costmap log for
stale observation buffers before opening RViz or subscribing to clouds.
Then check each camera in a sourced terminal.

```bash
for side in blue orange; do
  ros2 param dump "/rgbd_$side" | grep i_enable_lazy_publisher
  for stream in rgb stereo; do
    echo "$side $stream"
    ros2 topic echo --once "/rgbd_$side/$stream/camera_info" | grep -E '^(width|height):'
  done
  timeout 15 ros2 topic hz "/rgbd_$side/rgbd/points"
done
```

Expect four false lazy-publisher settings per camera, width 512, height 320
and roughly 15 synchronized clouds per second
per camera. Check that updates continue without repeated Sync node warnings.
Check that each camera still detects a surveyed tag at the intended distance.
Run `python3 -m pytest -q src/startup/test/test_oakd_config.py` to check the
parameter files without hardware.

## Hardware obstacle mapping

On hardware, `oakd.launch.py` starts six PCL filters in
`/rgbd_cropbox_container`. Each camera's `rgbd/points` cloud passes through
three CropBoxes for its arm and drum, arm link and the chassis. Blue uses
the front arm TF and orange uses the rear. Nav2 reads the resulting
`sensor_msgs/msg/PointCloud2` streams in their original optical frames.
The raw images used for AprilTag detection are unchanged.

With the robot stationary and the hardware launch running, check both paths
in a sourced terminal.

```bash
ros2 component list
timeout 15 ros2 topic hz /rgbd_blue/points_filtered
timeout 15 ros2 topic hz /rgbd_orange/points_filtered
```

Expect three components per camera and continuous updates near the raw cloud rate.
In RViz, compare each raw and filtered cloud in `base_link`. Confirm that
the arms disappear while an obstacle beyond each drum remains visible.

The hardware LiDAR launch passes `/unilidar/assembled_cloud` through eight
`pcl_ros::CropBox` components. The first five remove the front and rear
arms, their links and the chassis using TF. The footprint filter takes
`/unilidar/cloud_no_body` and removes points within X ±0.808 m, Y ±0.40 m
and Z −0.0392 to 0 m in `base_link`. The width matches Nav2's padded footprint
to remove low returns near the wheels. This fixed box can also hide low
objects beside the wheels or under a raised drum. It leaves the nominal
floor outside the box.

The side filter takes `/unilidar/cloud_no_footprint` and removes low returns
beside the chassis within X ±0.33 m, Y ±0.65 m and Z −0.0392 to +0.06 m in
`base_link`. This also hides real objects up to about 14 cm above the
nominal floor within that region.

The final filter takes `/unilidar/cloud_no_side` and removes central returns
above the chassis crop within X ±0.20 m, Y ±0.15 m and Z 0.22 to 0.34 m in
`base_link`. This covers the measured cluster above the electronics box.
RTAB-Map reads
`/unilidar/assembled_cloud_filtered` (`sensor_msgs/msg/PointCloud2`).
Point-LIO continues to use the raw cloud.

With the robot stationary, check `ros2 component list` for eight filters in
`/lidar_cropbox_container`. Compare `/unilidar/cloud_no_side` and
`/unilidar/assembled_cloud_filtered` in RViz with fixed frame
`base_link`. The electronics-box crop should remove the central cluster
while preserving returns beside the robot.
With disconnected actuators, check the displayed arm poses against the
physical arms because the CANivore backend estimates their positions.

On `canivore` and `serial`, RTAB-Map evaluates ground height relative to
`base_link`. The wheel bottoms are at Z = −0.0762 m. The ground limit of
−0.0292 m leaves 4.7 cm above a level floor. Surface normals and clustering
also affect classification. The hardware launch forwards the backend to
[Nav2](../robot_navigation/README.md#local-obstacle-heights) so its local
costmap uses the same nominal height limit in `odom`.

After building and sourcing the workspace, run
`python3 -m pytest -q src/startup/test/test_hardware_rtabmap.py`.
During a coordinated hardware check with `enable_rtabmap:=true`, use a fresh
map and inspect `/rtabmap/map` in RViz. Check that a level floor stays clear
and that a low rock or 17 cm pipe beyond the robot footprint appears occupied.

## Hardware RTAB-Map database

On `serial` and `canivore`, each launch with `enable_rtabmap:=true` starts a
fresh map by default. RTAB-Map clears and reuses `$ROS_HOME/rtabmap_hardware.db`
(`~/.ros/rtabmap_hardware.db` by default). The old `~/.ros/rtabmap.db` stays
untouched. Disabling RTAB-Map leaves all databases alone.

Hardware mapping sets `Rtabmap/TimeThr` to zero so slow updates alone do
not evict nodes from working memory. Memory use may grow on longer runs.
After AprilTag localization, monitor `ros2 run tf2_ros tf2_echo map odom`
and check that the correction stays consistent when the tag leaves view.

To resume the last run, append
`rtabmap_database_path:="${ROS_HOME:-$HOME/.ros}/rtabmap_hardware.db"`
to the usual hardware launch. The next launch without an explicit path
will clear that file again. To keep a map across default launches, use a
separate name such as `rtabmap_database_path:="$HOME/.ros/field.db"` from
the first run. RTAB-Map creates the file if needed and reopens it whenever
you supply that path.

To check both launch modes in the Jazzy dev container without starting
hardware, run these commands from the workspace root.

```bash
colcon build --symlink-install --packages-select startup
source setup_terminal.sh
python3 -m pytest -q src/startup/test/test_hardware_rtabmap.py
```

The tests check that only the default hardware path enables
`delete_db_on_start`. During a coordinated hardware run, the RTAB-Map log
should show the selected database path and, on a repeated default launch,
the removal of the previous hardware database.

## Optional blue and orange RGB-D simulation

Robot startup launches `DriveStraight` with `/ground_truth/odom` in Gazebo
and `/aft_mapped_to_init` on the other backends. To run it through the shared
command mux in Gazebo, see
[Berm entry and exit](../robot_super_intelligence/README.md#berm-entry-and-exit).

In the dev container, build and launch from the workspace root:

```bash
colcon build --packages-select startup --symlink-install
source install/setup.bash
ros2 launch startup launch.py robot_backend:=gazebo enable_rgbd:=true
```

This adds two Gazebo `rgbd_camera` sensors, facing opposite sides of the robot
(-Y/blue and +Y/orange in `frame_assembly`), each tilted 15 degrees downward.
The blue camera sits above the legacy `front_camera` position. The
original front/rear cameras are independent: front is blue and rear is orange.
The option defaults to `false`.
Restart the robot launch to change it; the sensor is part of the spawned URDF.

`launch.py` passes `enable_rgbd` to both Xacro and `gazebo.launch.py`. The latter
conditionally includes `rgbd_sim.launch.py`, which starts the dedicated
ROS bridges and RViz with `config/RGBDRViz.rviz` and simulation time enabled.
With `enable_nav2:=true`, RViz instead loads `robot_navigation/rviz/navigation.rviz`.
Pass `no_gui:=true` to suppress all simulation windows. With navigation enabled,
`enable_nav_view:=true` overrides that setting for the navigation RViz window;
`enable_nav_view:=false` hides only that view when other windows are enabled.
It does not start another simulator or spawn a separate camera.
If including `gazebo.launch.py` from another launch file, pass
`enable_rgbd:=true` there **and** when generating that launch's robot description.
The existing Gazebo launch expects a robot description publisher upstream.

| ROS topic | Type |
| --- | --- |
| `/rgbd_blue/color/image_raw` | `sensor_msgs/msg/Image` |
| `/rgbd_blue/depth/image_raw` | `sensor_msgs/msg/Image` |
| `/rgbd_blue/camera_info` | `sensor_msgs/msg/CameraInfo` |
| `/rgbd_blue/points` | `sensor_msgs/msg/PointCloud2` |

The orange camera publishes the same four topics under `/rgbd_orange`, using
`rgbd_orange_link` and `rgbd_orange_optical_frame`. Both cameras are controlled by
`enable_rgbd`. RTAB-Map consumes the blue RGB-D stream by default. Enable `RTABMap_sync`
to feed both cameras to RTAB-Map.

The image and calibration topics use sensor-data QoS and `rgbd_blue_optical_frame`. Gazebo's RGB and depth
share the same viewpoint and calibration; `/rgbd_blue/camera_info` describes both.
Depth is expected as `32FC1` in meters. The optical frame uses +Z forward,
+X right, +Y down and is connected to `frame_assembly` through `rgbd_blue_link`.

The native point cloud uses +X forward, +Y left, +Z up. A separate bridge sets
its header frame to `rgbd_blue_link`, preserving the optical frame for images.
This corrects the cloud's frame label without rotating its point coordinates.

Both simulated RGB-D cameras run at 320×240 and 10 Hz with an 87-degree horizontal
field of view. RGB clipping spans 0.10–10 m. Depth clipping spans 0.20–10 m
to model the OAK-D Wide near range. The simulation omits stereo matching,
the camera IMU and the hardware driver.

Configuration locations:

- `urdf/robot/urdf/rgbd.gazebo.xacro`: mounting pose, frames and sensor settings.
- `config/rgbd_bridge.yaml`: Gazebo-to-ROS topic mappings.
- `launch/rgbd_sim.launch.py`: image/calibration and point-cloud bridges, plus RViz.
- `config/RGBDRViz.rviz`: RViz layout loaded when RGB-D is enabled.

With the simulation running, check in another sourced container terminal:

```bash
ros2 topic list | grep rgbd_
ros2 topic hz /rgbd_blue/color/image_raw --qos-reliability best_effort
ros2 topic hz /rgbd_blue/depth/image_raw --qos-reliability best_effort
ros2 topic echo /rgbd_blue/camera_info --once --qos-reliability best_effort
ros2 topic echo /rgbd_blue/depth/image_raw --field encoding --once --qos-reliability best_effort
ros2 run tf2_ros tf2_echo frame_assembly rgbd_blue_optical_frame
```

In RViz, use `frame_assembly` as the fixed frame and an Image display for each
image topic, selecting Best Effort reliability.
Add a PointCloud2 display on `/rgbd_blue/points` with Best Effort reliability and
RGB8 color to see the colored cloud. Stop any manually started bridge for this
topic before launching, to avoid duplicate publishers.
Check that both images look forward and that nearby obstacles appear at plausible
depths. Expect `camera_info` to report 320×240 and the image topics to average
about 10 Hz when Gazebo runs at real time. Repeat for `/rgbd_orange`.

If ROS topics have no messages, check `gz topic -l` for `/rgbd_blue/image`,
`/rgbd_blue/depth_image`, `/rgbd_blue/camera_info` and `/rgbd_blue/points`, and check Gazebo's rendering logs.
The existing arena world already loads the required Sensors system with Ogre2.

## Optional RTAB-Map with RGB-D and LiDAR

Install `ros-jazzy-rtabmap-ros` in the dev container, rebuild `startup`, then run:

```bash
ros2 launch startup launch.py robot_backend:=gazebo enable_rtabmap:=true
```

`enable_rtabmap` defaults to false. Enabling it defaults both `enable_rgbd`
and `enable_lidar` to true. RTAB-Map places filtered LiDAR observations from
`/unilidar/cloud_filtered` in the occupancy grid using Gazebo ground-truth
odometry. With LiDAR enabled, scan matching, visual loop closures and proximity
matching are disabled. AprilTag observations on `/detections` can still correct
the map through graph optimization. Subscriptions use Best Effort QoS and simulation time.
RTAB-Map's own visualization window is enabled.

For RGB-D mapping alone, add `enable_lidar:=false`. For LiDAR alone,
add `enable_rgbd:=false`. Enabling RTAB-Map with both sensors disabled is an
error. Both sensor arguments also work independently of RTAB-Map; LiDAR defaults
to off when RTAB-Map is off. `enable_lidar` controls the simulated sensor and its
cloud/IMU bridges. The physical LiDAR launch for the serial backend is unchanged.
When launching `gazebo.launch.py` separately, pass the same sensor flags when
creating the robot description with Xacro.

Stop any manually launched RTAB-Map instance before using this option.
The existing controller configuration disables wheel odometry TF publication
(`enable_odom_tf: false`). Gazebo's OdometryPublisher supplies 3D ground-truth
`/ground_truth/odom` and `odom -> base_link` at 50 Hz, even with RTAB-Map disabled.
RTAB-Map publishes `map -> odom`; its visual and ICP odometry nodes are disabled.
Nav2 consumes the same ground-truth odometry, including measured body-frame
velocities. Real pitch, roll, and height changes on terrain are preserved.
Rebuild `startup` and restart the simulation to load the plugin and bridges.
The physical robot's odometry configuration is unchanged.

The database defaults to `/tmp/rgbd_visual_test.db`. With LiDAR enabled, the
launch starts a fresh map on each run; the AprilTag-prior configuration also
starts fresh when running RGB-D alone. Pass `rtabmap_database_path:=/tmp/another_test.db`
to choose a different database path.
In RViz, select fixed frame `map` and add `/rtabmap/cloud_map` as a PointCloud2
display to view the accumulated map. Odometry is published on
`/ground_truth/odom` for both LiDAR and RGB-D simulation mapping.

### Check the NASA arena perimeter in Gazebo

All five NASA worlds include the same [arena frame](models/arena_frame_nasa/model.sdf).
Four fixed gray PVC pipes, each 17 cm in diameter, sit on the floor against
the inside faces of the existing walls. Their visual and collision cylinders
meet at the corners. The wall coordinates stay the same. At pipe center
height, the clear rectangle spans X = 0.17–6.71 m and Y = 0.17–4.83 m.
The UCF arena has no perimeter pipes.

From the workspace root in the Jazzy container, launch the rocky NASA arena.
This check uses simulation only.

```bash
./gazebo_nav_deploy.sh choose_sim_map:=arena_nasa_copy2.world
```

In Gazebo, check all four corners for gaps and the left wall for the
AprilTag board above the pipe. The rock nearest the top pipe moved inward
14 cm in `arena_nasa_copy2.world` and 7 cm in `arena_nasa_copy3.world`.
To check the pipe dimensions and tag priors without launching a simulator,
run `python3 -m pytest -q src/startup/test/test_arena_origins.py` in the
sourced container. All cases should pass.

### Anchor a fresh RTAB-Map map with surveyed AprilTags

On hardware (`canivore` or `serial`), `arena_name:=ARENA_12X12` with the
default `rtabmap_marker_priors:=auto` places the center of tag 1's printed
face at `(0, 0, 0.25)` m, facing +X. To verify the prior with the robot
stationary, open AprilTagGate with tag 1 visible and compare the robot's
pose from `ros2 run tf2_ros tf2_echo map base_link` with its measured
position relative to the tag.

For other hardware layouts and in Gazebo, `auto` selects tag 1's surveyed
pose for the bundled world. Each world's lower-X/lower-Y interior corner is `(0, 0)`.
The NASA worlds span `x=0..6.88`, `y=0..5`; the UCF clear interior spans
`x=0..9.04`, `y=0..4.47` (excluding wall thickness).

`startup/marker_priors.py` uses the detector's PnP frame with X image-right,
Y image-up and Z out of the printed face. Only tag 1 has a fixed prior.
The default `arena_nasa.world` has a single tag centered at `(0, 1, 0.25)`.
Its textured face is at `(0.005, 1, 0.25)` with RPY `(pi/2, 0, pi/2)`.
The three NASA copy worlds and the crater world place the four-tag board
at `(0.05, 0.5, 0.45)`, leaving 1.5 cm between the bottom row and the top
of the pipe. Their tag-1 face is approximately at `(0.055, 0.5, 0.45)`.

Override with `rtabmap_marker_priors:="id x y z roll pitch yaw"` for a custom
layout, or an empty value to disable priors. Positions are meters and angles
radians. Keep the default `pose_estimation_method:=pnp` in `apriltag_ros`.

The launch enables RTAB-Map prior optimization and uses its g2o optimizer.
AprilTag observations still have finite uncertainty. The map is anchored when
RTAB-Map processes a detection of one of these tags; ground-truth odometry then
tracks relative motion as usual. Open the gate and keep a board tag in view so the
initial graph can acquire its global anchor. These
defaults apply to the bundled NASA world; change `rtabmap_marker_priors` when
using tags at different positions.

The default optimizer setting requires an RTAB-Map build with g2o support. For
a build with GTSAM instead, pass `rtabmap_optimizer_strategy:=2`. The launch
rejects malformed priors; it requires unique positive tag IDs and six finite
pose values per ID. Both AprilTag nodes follow the selected backend clock so their
detection timestamps can be transformed against TF.

Teleoperation uses `turn_speed_scale: 2.0` to double commanded turning speed.
The controller angular velocity limits are ±1.6 rad/s (previously ±0.8 rad/s).

## Synchronize both RGB-D cameras for RTAB-Map

```bash
ros2 launch startup launch.py robot_backend:=gazebo enable_rtabmap:=true rtabmap_sync:=true
```

`rtabmap_sync` defaults to false and requires `enable_rgbd:=true`. It starts
one `rtabmap_sync/rgbd_sync` node per camera, producing
`/rgbd_blue/rgbd_image` and `/rgbd_orange/rgbd_image`. A
`rtabmap_sync/rgbdx_sync` node synchronizes both into `/rgbd_images`
(`rtabmap_msgs/msg/RGBDImages`). This bundles both cameras with their own
calibration and frames; it does not stitch their depth images into one view.
Approximate synchronization allows at most 20 ms between inputs, with Best
Effort QoS and simulation time.

RTAB-Map and its visualization use
`subscribe_rgbd=true`, `rgbd_cameras=0` and the combined topic. Multi-camera
visual estimation uses `Vis/EstimationType=0`. Synchronizing the cameras leaves
the LiDAR mapping and AprilTag settings unchanged.
The sync pipeline can also run with RTAB-Map disabled by setting
`enable_rgbd:=true RTABMap_sync:=true`.

## Front/rear camera color

The simulated front and rear cameras render in grayscale (`mono8`) by default,
matching the monochrome OV9281 cameras on the robot. For color (`rgb8`), launch with:

```bash
ros2 launch startup launch.py robot_backend:=gazebo color_cameras:=true
```

Like `enable_rgbd`, this is baked into the spawned URDF, so restart the launch to
change it. It does not affect the RGB-D cameras, which are always color.

The same flag applies to the real cameras (`robot_backend:=serial`): by default
`v4l2_camera` converts the YUYV frames to `mono8` before the H.264 encoder, and
`color_cameras:=true` publishes the native `yuv422_yuy2` instead.
### Arena diagram with all obstacles converted to craters

`world/arena_nasa_craters.world` uses a fixed layout matching the supplied arena
illustration approximately. All seven blue rock markers become 0.35 m diameter,
0.18 m deep bowls. All three orange crater markers become 0.45 m diameter,
0.25 m deep bowls. These diameters use the midpoints of the diagram's 30–40 cm
and 40–50 cm ranges; depths are simulation choices, not specified by the image.
The starting and construction zones stay flat, and the central column remains.
Random rock populations have been removed from this world.

Centers are estimated from the illustration. The arena interior remains
x=0..6.88 m, y=0..5 m. The terrain mesh remains centered locally and is
placed at `(3.44, 2.5)` in the world. The generator uses local Y coordinates
centered on zero. Edit
`models/arena_terrain/generate_heightmap.py` to change positions or dimensions,
then run it to regenerate the PNG and visual/collision mesh. The mesh uses
fine cells around craters and coarse triangles over flat ground. Its maximum
subdivision depth of 8 keeps the former grid's roughly 2.7 x 2 cm crater detail,
with shared edge vertices so the different resolutions meet without cracks.
The generated OBJ has about 4,200 vertices and 8,300 triangles (0.54 MB).
Restart deployment with a fresh RTAB-Map database after replacing the terrain.
