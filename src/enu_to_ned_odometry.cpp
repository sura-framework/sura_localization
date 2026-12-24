#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <array>
#include <memory>
#include <string>

namespace
{

std::array<double, 36> transform_covariance(
  const std::array<double, 36> & covariance,
  const tf2::Matrix3x3 & rotation,
  const tf2::Vector3 & offset)
{
  const tf2::Matrix3x3 skew(
    0.0, -offset.z(), offset.y(),
    offset.z(), 0.0, -offset.x(),
    -offset.y(), offset.x(), 0.0);
  const tf2::Matrix3x3 lever_arm = rotation * skew;

  double jacobian[6][6]{};
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      jacobian[row][col] = rotation[row][col];
      jacobian[row][col + 3] = -lever_arm[row][col];
      jacobian[row + 3][col + 3] = rotation[row][col];
    }
  }

  std::array<double, 36> result{};
  for (int row = 0; row < 6; ++row) {
    for (int col = 0; col < 6; ++col) {
      for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 6; ++j) {
          result[row * 6 + col] +=
            jacobian[row][i] * covariance[i * 6 + j] * jacobian[col][j];
        }
      }
    }
  }
  return result;
}

}  // namespace

namespace sura_localization
{

class EnuToNedOdometry : public rclcpp::Node
{
public:
  explicit EnuToNedOdometry(const rclcpp::NodeOptions & options)
  : Node("enu_to_ned_odometry", options),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    const auto input_topic = declare_parameter<std::string>(
      "input_topic", "/cirtesub/sensors/gps/odometry");
    const auto output_topic = declare_parameter<std::string>(
      "output_topic", "/cirtesub/sensors/gps/odometry_ned");
    target_frame_ = declare_parameter<std::string>("frame_id", "world_ned");
    child_frame_ = declare_parameter<std::string>("child_frame_id", "");

    publisher_ = create_publisher<nav_msgs::msg::Odometry>(output_topic, 10);
    subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      input_topic, 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        on_odometry(*msg);
      });

    RCLCPP_INFO(
      get_logger(), "Transforming odometry %s to %s",
      input_topic.c_str(), target_frame_.c_str());
  }

private:
  void on_odometry(const nav_msgs::msg::Odometry & msg)
  {
    if (msg.child_frame_id.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring odometry without child_frame_id: the twist frame is unknown");
      return;
    }

    const auto & target_child = child_frame_.empty() ? msg.child_frame_id : child_frame_;

    try {
      const rclcpp::Time stamp(msg.header.stamp);
      const auto world_transform = tf_buffer_.lookupTransform(
        target_frame_, msg.header.frame_id, stamp,
        rclcpp::Duration::from_seconds(0.1));

      tf2::Transform world_from_parent;
      tf2::fromMsg(world_transform.transform, world_from_parent);

      tf2::Transform parent_from_source;
      tf2::fromMsg(msg.pose.pose, parent_from_source);

      tf2::Transform source_from_target;
      source_from_target.setIdentity();
      if (target_child != msg.child_frame_id) {
        const auto child_transform = tf_buffer_.lookupTransform(
          msg.child_frame_id, target_child, stamp,
          rclcpp::Duration::from_seconds(0.1));
        tf2::fromMsg(child_transform.transform, source_from_target);
      }

      nav_msgs::msg::Odometry converted = msg;
      converted.header.frame_id = target_frame_;
      converted.child_frame_id = target_child;
      tf2::toMsg(world_from_parent * parent_from_source * source_from_target,
        converted.pose.pose);
      converted.pose.covariance = transform_covariance(
        msg.pose.covariance,
        tf2::Matrix3x3(world_from_parent.getRotation()),
        parent_from_source.getBasis() * source_from_target.getOrigin());

      const tf2::Matrix3x3 target_from_source = source_from_target.getBasis().transpose();
      const tf2::Vector3 linear(
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z);
      const tf2::Vector3 angular(
        msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z);
      const tf2::Vector3 transformed_linear =
        target_from_source * (linear + angular.cross(source_from_target.getOrigin()));
      const tf2::Vector3 transformed_angular = target_from_source * angular;
      converted.twist.twist.linear.x = transformed_linear.x();
      converted.twist.twist.linear.y = transformed_linear.y();
      converted.twist.twist.linear.z = transformed_linear.z();
      converted.twist.twist.angular.x = transformed_angular.x();
      converted.twist.twist.angular.y = transformed_angular.y();
      converted.twist.twist.angular.z = transformed_angular.z();
      converted.twist.covariance = transform_covariance(
        msg.twist.covariance, target_from_source, source_from_target.getOrigin());

      publisher_->publish(converted);
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Cannot transform odometry from %s/%s to %s/%s: %s",
        msg.header.frame_id.c_str(), msg.child_frame_id.c_str(),
        target_frame_.c_str(), target_child.c_str(), error.what());
    }
  }

  std::string target_frame_;
  std::string child_frame_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
};

}  // namespace sura_localization

RCLCPP_COMPONENTS_REGISTER_NODE(sura_localization::EnuToNedOdometry)
