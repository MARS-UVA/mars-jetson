#include "conversion.hpp"

#include <tf2_eigen/tf2_eigen.hpp>

namespace robot_odometry
{
namespace
{
using Matrix6 = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;

Eigen::Matrix3d skew(const Eigen::Vector3d & v)
{
  Eigen::Matrix3d m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}

void propagate(std::array<double, 36> & covariance, const Matrix6 & jacobian)
{
  Eigen::Map<Matrix6> matrix(covariance.data());
  matrix = (jacobian * matrix * jacobian.transpose()).eval();
}
}  // namespace

Odometry convert(const Odometry & raw, const Eigen::Isometry3d & base_from_imu)
{
  Odometry out = raw;
  out.header.frame_id = "odom";
  out.child_frame_id = "base_link";

  // Express relative motion between the initial and current IMU in base coordinates
  // at both ends. Identity motion remains identity even with an offset mount.
  Eigen::Isometry3d imu_motion;
  tf2::fromMsg(raw.pose.pose, imu_motion);
  const Eigen::Isometry3d base_motion = base_from_imu * imu_motion * base_from_imu.inverse();
  out.pose.pose = tf2::toMsg(base_motion);

  const auto rotation = base_from_imu.linear();
  const auto offset = base_from_imu.translation();
  Matrix6 pose_j = Matrix6::Zero();
  pose_j.topLeftCorner<3, 3>() = rotation;
  pose_j.bottomRightCorner<3, 3>() = rotation;
  pose_j.topRightCorner<3, 3>() = skew(base_motion.linear() * offset) * rotation;
  propagate(out.pose.covariance, pose_j);

  // Point-LIO's linear velocity is in its world frame, angular velocity in IMU axes.
  // At the base origin v_base = v_imu - omega x offset, all in current base axes.
  Matrix6 twist_j = Matrix6::Zero();
  twist_j.topLeftCorner<3, 3>() = rotation * imu_motion.linear().transpose();
  twist_j.topRightCorner<3, 3>() = skew(offset) * rotation;
  twist_j.bottomRightCorner<3, 3>() = rotation;
  Eigen::Matrix<double, 6, 1> velocity;
  tf2::fromMsg(raw.twist.twist, velocity);
  out.twist.twist = tf2::toMsg(Eigen::Matrix<double, 6, 1>(twist_j * velocity));
  propagate(out.twist.covariance, twist_j);
  return out;
}
}  // namespace robot_odometry
