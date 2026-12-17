#pragma once

#include <Eigen/Geometry>
#include <nav_msgs/msg/odometry.hpp>

namespace robot_odometry
{
using Odometry = nav_msgs::msg::Odometry;

Odometry convert(const Odometry & raw, const Eigen::Isometry3d & base_from_imu);
}  // namespace robot_odometry
