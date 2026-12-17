#include <optional>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "conversion.hpp"

namespace robot_odometry
{
class PointLioAdapter : public rclcpp::Node
{
public:
  PointLioAdapter()
  : Node("point_lio_adapter"), buffer_(get_clock()), listener_(buffer_), broadcaster_(*this)
  {
    publisher_ = create_publisher<Odometry>("odom_corrected", 10);
    subscription_ = create_subscription<Odometry>(
      "point_lio/odom", 10, [this](const Odometry & msg) {publish(msg);});
  }

private:
  void publish(const Odometry & raw)
  {
    if (raw.header.frame_id != "point_lio_odom" || raw.child_frame_id != "unilidar_imu") {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "Expected point_lio_odom -> unilidar_imu, received %s -> %s",
        raw.header.frame_id.c_str(), raw.child_frame_id.c_str());
      return;
    }
    if (!mount_) {
      try {
        mount_ = tf2::transformToEigen(
          buffer_.lookupTransform("base_link", raw.child_frame_id, tf2::TimePointZero));
      } catch (const tf2::TransformException & error) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Waiting for fixed IMU mount: %s", error.what());
        return;
      }
    }

    const auto odom = convert(raw, *mount_);
    geometry_msgs::msg::TransformStamped tf;
    tf.header = odom.header;
    tf.child_frame_id = odom.child_frame_id;
    tf.transform.translation.x = odom.pose.pose.position.x;
    tf.transform.translation.y = odom.pose.pose.position.y;
    tf.transform.translation.z = odom.pose.pose.position.z;
    tf.transform.rotation = odom.pose.pose.orientation;
    broadcaster_.sendTransform(tf);
    publisher_->publish(odom);
  }

  tf2_ros::Buffer buffer_;
  tf2_ros::StaticTransformListener listener_;
  tf2_ros::TransformBroadcaster broadcaster_;
  std::optional<Eigen::Isometry3d> mount_;
  rclcpp::Publisher<Odometry>::SharedPtr publisher_;
  rclcpp::Subscription<Odometry>::SharedPtr subscription_;
};
}  // namespace robot_odometry

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robot_odometry::PointLioAdapter>());
  rclcpp::shutdown();
  return 0;
}
