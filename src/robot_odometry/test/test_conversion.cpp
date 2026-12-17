#include <cmath>
#include <gtest/gtest.h>

#include "conversion.hpp"

namespace robot_odometry
{
TEST(Conversion, InvertedBackwardMount)
{
  Eigen::Isometry3d mount = Eigen::Isometry3d::Identity();
  mount.linear().diagonal() << -1, 1, -1;
  mount.translation().z() = 0.55;
  Odometry raw;
  raw.header.stamp.sec = 42;
  raw.header.stamp.nanosec = 987;
  raw.pose.pose.orientation.w = 1;
  raw.pose.pose.position.x = -2;
  raw.twist.twist.linear.x = -1;
  raw.twist.twist.angular.z = -0.3;
  const auto out = convert(raw, mount);
  EXPECT_EQ(out.header.stamp, raw.header.stamp);
  EXPECT_EQ(out.header.frame_id, "odom");
  EXPECT_EQ(out.child_frame_id, "base_link");
  EXPECT_DOUBLE_EQ(out.pose.pose.position.x, 2);
  EXPECT_DOUBLE_EQ(out.pose.pose.position.z, 0);
  EXPECT_DOUBLE_EQ(out.twist.twist.linear.x, 1);
  EXPECT_DOUBLE_EQ(out.twist.twist.angular.z, 0.3);
}

TEST(Conversion, ForwardVelocityAfterLeftTurn)
{
  Odometry raw;
  raw.pose.pose.orientation.w = std::sqrt(0.5);
  raw.pose.pose.orientation.z = std::sqrt(0.5);
  raw.twist.twist.linear.y = 1;
  raw.twist.covariance[7] = 0.2;
  const auto out = convert(raw, Eigen::Isometry3d::Identity());
  EXPECT_NEAR(out.twist.twist.linear.x, 1, 1e-12);
  EXPECT_NEAR(out.twist.twist.linear.y, 0, 1e-12);
  EXPECT_NEAR(out.twist.covariance[0], 0.2, 1e-12);
}

TEST(Conversion, OffsetImuDuringInPlaceTurn)
{
  Eigen::Isometry3d mount = Eigen::Isometry3d::Identity();
  mount.translation().x() = 0.5;
  Odometry raw;
  raw.pose.pose.orientation.w = 0;
  raw.pose.pose.orientation.z = 1;
  raw.pose.pose.position.x = -1;
  raw.twist.twist.angular.z = 2;
  raw.twist.twist.linear.y = -1;
  raw.pose.covariance[35] = 0.4;
  raw.twist.covariance[35] = 0.8;
  const auto out = convert(raw, mount);
  EXPECT_DOUBLE_EQ(out.pose.pose.position.x, 0);
  EXPECT_DOUBLE_EQ(out.twist.twist.linear.y, 0);
  EXPECT_DOUBLE_EQ(out.twist.twist.angular.z, 2);
  EXPECT_DOUBLE_EQ(out.pose.covariance[7], 0.1);
  EXPECT_DOUBLE_EQ(out.twist.covariance[7], 0.2);
  EXPECT_DOUBLE_EQ(out.twist.covariance[11], -0.4);
  EXPECT_DOUBLE_EQ(out.twist.covariance[31], -0.4);
}
}  // namespace robot_odometry
