# robot_odometry

`point_lio_adapter` converts the unmodified Point-LIO submodule's IMU motion into
blue-forward Bruno odometry. The [hardware launch](../startup/README.md#hardware-odometry)
starts it alongside Point-LIO.

On hardware, `oak_imu_ekf` fuses raw gyro and accelerometer samples from
`/rgbd_blue/imu/data` and `/rgbd_orange/imu/data` by default. It uses the
robot's camera optical transforms and the IMU offsets read from the two
OAK-D Wide calibrations. Verify the calibration before replacing either
camera or changing the mount.

The EKF tracks angular velocity, angular acceleration, and specific force
at the `unilidar_imu` origin. Each measurement accounts for tangential and
centripetal acceleration at that camera's location. The node queues samples
for 40 ms to process them in timestamp order. It publishes reliable
`sensor_msgs/msg/Imu` on `/imu/oak_fused` with the sensor timestamp and
gravity still present. Point-LIO integrates those measurements. Fusion
continues with one camera if the other drops out and stops publishing
when both streams stop. The node reports missing streams in its log.

## Build and verify without hardware

From the workspace root in the Jazzy container, run

```bash
colcon build --symlink-install --packages-select robot_odometry
source setup_terminal.sh
colcon test --packages-select robot_odometry
colcon test-result --test-result-base build/robot_odometry --verbose
```

Expect zero failures. The tests cover a backwards, upside-down sensor, forward
motion after a turn, rotation with an offset IMU, timestamps and covariance.
They also check acceleration compensation with both cameras, operation
after one camera stops, and rejection of late or invalid measurements.

## Run and connect

For standalone tests, run `ros2 run robot_odometry point_lio_adapter` with the
inputs below. The hardware launch already starts one instance.
All names below assume the root namespace and the same ROS clock on both nodes.

- Publish a fixed path from `base_link` to `unilidar_imu` on `/tf_static` using the
  measured mount. The adapter skips messages until this path exists, then caches
  it until restart. Keep the Unitree driver's dynamic IMU TF off the shared tree.
- Run stock Point-LIO with `odom_only: true`, `odom_header_frame_id: point_lio_odom`
  and `odom_child_frame_id: unilidar_imu`. Remap its `/odom_corrected` to
  `/point_lio/odom` and its `/tf` to `/point_lio/tf` **on Point-LIO only**.
  The adapter rejects other frame IDs. Remove the Jetson's local alignment patch
  before using this pipeline to avoid applying the mount twice.
- Input `/point_lio/odom` and output `/odom_corrected` use `nav_msgs/msg/Odometry`
  with reliable, volatile QoS and depth 10 on the adapter. The adapter also broadcasts
  `odom` to `base_link` on `/tf` with the same pose and original measurement timestamp.
  It must be the sole publisher of that transform.

## Conversion assumptions

The raw world axes must correspond to the initial IMU axes for a level start.
With mount transform M from IMU to base coordinates and raw IMU motion T, the
base motion is M T M⁻¹. Verify the gravity sign and initial attitude on Bruno
before enabling navigation. No mounting angles are hardcoded.

This adapter is specific to Point-LIO's `set_twist`. Linear velocity is expressed
in the raw world frame and angular velocity in the IMU frame. Eigen rotates both
into current base axes and removes velocity due to rotation about the base.
The adapter propagates each 6×6 covariance using its transformation Jacobian,
assuming a known mount and fixed orientation for the velocity conversion.
It does not estimate missing input uncertainties or fuse other sensors.
