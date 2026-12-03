# Crater Detection

It:

- subscribes to `/rtabmap/local_grid_ground`
- finds ground plane and points below ground plane to find craters
- publishes a `visualization_msgs/msg/MarkerArray` to `/crater_detection/diagnostics`, which shows the ground plane, points below the ground plane, and detected craters

## Test

```sh
colcon build --packages-select crater_detection
ros2 run crater_detection crater_detection
./gazebo_deploy.sh enable_rtabmap:=true enable_nav2:=true choose_sim_map:=arena_nasa_craters.world
```

To view diagnostic markers in rviz:

- click Add
- select MarkerArray and click OK
- in the MarkerArray's "Topic" field, type `/crater_detection/diagnostics`
- the ground plane (translucent gray), points below ground plane (yellow), and detected craters (red circles) should appear

## Notes

- point clouds from `/rtabmap/cloud_obstacles` or `/rtabmap/local_grid_obstacle` might be useless (they are currently unused)
- circles are fitted using RANSAC instead of Hough Transform
- whether downsampling is pointless or not depends on the `--Grid/CellSize` rtabmap argument (currently `0.01` meters, see [gazebo.launch.py](../startup/launch/gazebo.launch.py) `rtabmap_args` variable) and the `VoxelGrid` leaf size used here (currently also `0.01` meters); since both values are currently `0.01`, downsampling has no real effect right now

