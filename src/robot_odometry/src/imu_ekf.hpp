#pragma once

#include <cmath>
#include <optional>

#include <Eigen/Core>
#include <Eigen/Cholesky>
#include <Eigen/Geometry>

namespace robot_odometry
{
// All quantities are expressed in the output IMU axes. The state is
// angular velocity, angular acceleration, and specific force at its origin.
class ImuEkf
{
public:
  using Vector = Eigen::Vector3d;
  using State = Eigen::Matrix<double, 9, 1>;
  using Covariance = Eigen::Matrix<double, 9, 9>;

  bool update(double t, const Vector & gyro, const Vector & force, const Vector & offset)
  {
    if (!std::isfinite(t) || !gyro.allFinite() || !force.allFinite() || !offset.allFinite() ||
      (time_ && t < *time_))
    {
      return false;
    }
    if (!time_ || t - *time_ > 0.25) {
      state_ << gyro, Vector::Zero(), force - gyro.cross(gyro.cross(offset));
      covariance_.setIdentity();
      time_ = t;
      return true;
    }

    const double dt = t - *time_;
    time_ = t;
    Covariance transition = Covariance::Identity();
    transition.block<3, 3>(0, 3).diagonal().setConstant(dt);
    state_ = transition * state_;
    covariance_ = (transition * covariance_ * transition.transpose()).eval();
    // Continuous process noise for angular rate, its derivative, and specific force.
    covariance_.diagonal().segment<3>(0).array() += 0.01 * dt;
    covariance_.diagonal().segment<3>(3).array() += 2.0 * dt;
    covariance_.diagonal().segment<3>(6).array() += 1.0 * dt;

    const Vector omega = state_.head<3>();
    const Vector alpha = state_.segment<3>(3);
    // Rigid-body acceleration at a displaced IMU adds tangential and centripetal terms.
    const Vector predicted = state_.tail<3>() + alpha.cross(offset) +
      omega.cross(omega.cross(offset));
    Eigen::Matrix<double, 6, 9> jacobian = Eigen::Matrix<double, 6, 9>::Zero();
    jacobian.block<3, 3>(0, 0).setIdentity();
    jacobian.block<3, 3>(3, 0) = omega * offset.transpose() -
      2 * offset * omega.transpose() + omega.dot(offset) * Eigen::Matrix3d::Identity();
    jacobian.block<3, 3>(3, 3) <<
      0, offset.z(), -offset.y(), -offset.z(), 0, offset.x(), offset.y(), -offset.x(), 0;
    jacobian.block<3, 3>(3, 6).setIdentity();

    using MeasurementCovariance = Eigen::Matrix<double, 6, 6>;
    MeasurementCovariance noise = MeasurementCovariance::Zero();
    noise.diagonal() << 0.000225, 0.000225, 0.000225, 0.0625, 0.0625, 0.0625;
    const MeasurementCovariance innovation = jacobian * covariance_ * jacobian.transpose() + noise;
    const Eigen::Matrix<double, 9, 6> gain =
      innovation.ldlt().solve(jacobian * covariance_).transpose();
    Eigen::Matrix<double, 6, 1> residual;
    residual << gyro - omega, force - predicted;
    state_ += gain * residual;
    const Covariance correction = Covariance::Identity() - gain * jacobian;
    covariance_ = (correction * covariance_ * correction.transpose() +
      gain * noise * gain.transpose()).eval();
    return true;
  }

  const State & state() const {return state_;}
  const Covariance & covariance() const {return covariance_;}

private:
  std::optional<double> time_;
  State state_ = State::Zero();
  Covariance covariance_ = Covariance::Identity();
};
}  // namespace robot_odometry
