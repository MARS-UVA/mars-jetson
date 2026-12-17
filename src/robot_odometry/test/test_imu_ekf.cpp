#include <limits>

#include <gtest/gtest.h>

#include "imu_ekf.hpp"

namespace robot_odometry
{
TEST(ImuEkf, RemovesLeverArmAccelerationInBothDirections)
{
  for (const double direction : {-1.0, 1.0}) {
    ImuEkf filter;
    using V = ImuEkf::Vector;
    const V front(0.3, 0.15, -0.4);
    const V rear(-0.3, -0.15, -0.4);
    const V gravity(0, 0, -9.81);
    const V alpha(0, 0, direction * 0.2);
    for (int i = 0; i < 200; ++i) {
      const double time = 0.01 * i;
      const V omega(0, 0, direction * 0.25 + alpha.z() * time);
      const V & offset = i % 2 == 0 ? front : rear;
      const V acceleration = gravity + alpha.cross(offset) + omega.cross(omega.cross(offset));
      ASSERT_TRUE(filter.update(time, omega, acceleration, offset));
      if (i > 150) {
        EXPECT_TRUE(filter.state().head<3>().isApprox(omega, 0.02));
        EXPECT_LT((filter.state().tail<3>() - gravity).norm(), 0.025);
      }
    }
  }
}

TEST(ImuEkf, ContinuesOnOneCameraAndRejectsInvalidSamples)
{
  ImuEkf filter;
  using V = ImuEkf::Vector;
  for (int i = 0; i < 100; ++i) {
    const V offset(i < 30 && i % 2 ? -0.4 : 0.4, 0, -0.4);
    const V omega(0, 0, 0.4);
    const V force(0, 0, -9.81);
    EXPECT_TRUE(filter.update(i * 0.01, omega, force + omega.cross(omega.cross(offset)), offset));
    EXPECT_TRUE(filter.state().tail<3>().isApprox(force, 0.001));
  }
  EXPECT_FALSE(filter.update(0.1, V::Zero(), V::Zero(), V::Zero()));
  EXPECT_FALSE(filter.update(
    1.0, V(std::numeric_limits<double>::quiet_NaN(), 0, 0), V::Zero(), V::Zero()));
  EXPECT_NEAR(filter.state()(2), 0.4, 0.001);
}
}  // namespace robot_odometry
