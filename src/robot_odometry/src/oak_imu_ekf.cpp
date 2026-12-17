#include <array>
#include <chrono>
#include <map>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "imu_ekf.hpp"

namespace robot_odometry
{
using Imu = sensor_msgs::msg::Imu;

class OakImuEkf : public rclcpp::Node
{
public:
  OakImuEkf()
  : Node("oak_imu_ekf"), buffer_(get_clock()), listener_(buffer_)
  {
    publisher_ = create_publisher<Imu>("/imu/oak_fused", 100);
    for (const auto * color : {"blue", "orange"}) {
      const std::string camera = std::string("rgbd_") + color;
      auto & input = inputs_[std::string(color) == "blue" ? 0 : 1];
      input.camera = camera;
      input.subscription = create_subscription<Imu>(
        "/" + camera + "/imu/data", rclcpp::SensorDataQoS(),
        [this, source = &input](const Imu::ConstSharedPtr msg) {receive(*source, msg);});
    }
    using namespace std::chrono_literals;
    timer_ = create_wall_timer(5ms, [this] {drain();});
  }

private:
  static constexpr auto output_frame = "unilidar_imu";

  struct Input
  {
    std::string camera;
    std::optional<Eigen::Isometry3d> mount;
    std::optional<rclcpp::Time> received;
    rclcpp::Subscription<Imu>::SharedPtr subscription;
  };

  struct Sample
  {
    Imu::ConstSharedPtr message;
    Eigen::Isometry3d mount;
  };

  void receive(Input & input, const Imu::ConstSharedPtr & msg)
  {
    if (msg->header.frame_id != input.camera + "_imu_frame") {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "Unexpected IMU frame '%s' for %s",
        msg->header.frame_id.c_str(), input.camera.c_str());
      return;
    }
    const auto now = get_clock()->now();
    const rclcpp::Time stamp(msg->header.stamp, now.get_clock_type());
    if (stamp.nanoseconds() == 0 || std::abs((now - stamp).seconds()) > 0.25) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Discarding out-of-date OAK IMU data");
      return;
    }
    if (!input.mount) {
      try {
        auto mount = tf2::transformToEigen(buffer_.lookupTransform(
          output_frame, input.camera + "_rgb_camera_optical_frame", tf2::TimePointZero));
        // On the two OAK-D Wides, the driver reports the IMU in optical axes.
        // Their EEPROMs give the same IMU origin in RGB optical coordinates in cm.
        mount.translate(Eigen::Vector3d(0.04, 0.020264, -0.002));
        input.mount = mount;
      } catch (const tf2::TransformException & error) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "Waiting for the OAK IMU mount: %s", error.what());
        return;
      }
    }
    input.received = now;
    pending_.emplace(stamp.nanoseconds(), Sample{msg, *input.mount});
  }

  void drain()
  {
    const auto now = get_clock()->now();
    if (last_time_ && now < *last_time_) {
      pending_.clear();
      filter_ = ImuEkf{};
      published_.reset();
      for (auto & input : inputs_) {
        input.received.reset();
      }
    }
    last_time_ = now;
    // The two USB streams can arrive in either order. Reorder by sensor timestamp.
    const auto cutoff = now.nanoseconds() - 40000000;
    while (!pending_.empty() && pending_.begin()->first <= cutoff) {
      auto entry = pending_.extract(pending_.begin());
      const auto & sample = entry.mapped();
      const auto & msg = *sample.message;
      if (now.nanoseconds() - entry.key() > 250000000 ||
        (published_ && entry.key() <= *published_))
      {
        continue;
      }
      const auto & g = msg.angular_velocity;
      const auto & a = msg.linear_acceleration;
      if (filter_.update(
          entry.key() * 1e-9, sample.mount.linear() * Eigen::Vector3d(g.x, g.y, g.z),
          sample.mount.linear() * Eigen::Vector3d(a.x, a.y, a.z), sample.mount.translation()))
      {
        if (pending_.empty() || pending_.begin()->first != entry.key()) {
          publish(msg.header.stamp);
          published_ = entry.key();
        }
      }
    }
    for (const auto & input : inputs_) {
      if (!input.received || (now - *input.received).seconds() > 0.25) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "No recent IMU samples from %s", input.camera.c_str());
      }
    }
  }

  void publish(const builtin_interfaces::msg::Time & stamp)
  {
    Imu msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = output_frame;
    // Point-LIO integrates gyro and specific force itself, including gravity.
    msg.orientation.w = 1.0;
    msg.orientation_covariance[0] = -1.0;
    const auto & x = filter_.state();
    msg.angular_velocity.x = x(0);
    msg.angular_velocity.y = x(1);
    msg.angular_velocity.z = x(2);
    msg.linear_acceleration.x = x(6);
    msg.linear_acceleration.y = x(7);
    msg.linear_acceleration.z = x(8);
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        msg.angular_velocity_covariance[3 * row + col] = filter_.covariance()(row, col);
        msg.linear_acceleration_covariance[3 * row + col] = filter_.covariance()(row + 6, col + 6);
      }
    }
    publisher_->publish(msg);
  }

  std::array<Input, 2> inputs_;
  tf2_ros::Buffer buffer_;
  tf2_ros::StaticTransformListener listener_;
  ImuEkf filter_;
  std::optional<rclcpp::Time> last_time_;
  std::optional<int64_t> published_;
  std::multimap<int64_t, Sample> pending_;
  rclcpp::Publisher<Imu>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace robot_odometry

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robot_odometry::OakImuEkf>());
  rclcpp::shutdown();
}
