#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <random>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace
{
double normalize_angle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double yaw_from_quaternion(const geometry_msgs::msg::Quaternion & q)
{
  const double sin_yaw = 2.0 * (q.w * q.z + q.x * q.y);
  const double cos_yaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(sin_yaw, cos_yaw);
}

geometry_msgs::msg::Quaternion quaternion_from_yaw(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(0.5 * yaw);
  q.w = std::cos(0.5 * yaw);
  return q;
}
}  // namespace

class OdomNoiseInjector : public rclcpp::Node
{
public:
  OdomNoiseInjector()
  : Node("odom_noise_injector"),
    rng_(static_cast<std::mt19937::result_type>(
        declare_parameter<int64_t>("random_seed", 42)))
  {
    input_topic_ = declare_parameter<std::string>(
      "input_topic", "/ground_truth/odom");
    output_topic_ = declare_parameter<std::string>("output_topic", "/odom");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");

    noise_level_ = std::clamp(
      declare_parameter<double>("noise_level", 1.0), 0.0, 1.0);
    x_scale_at_level_1_ = declare_parameter<double>(
      "x_scale_at_level_1", 1.01);
    y_scale_at_level_1_ = declare_parameter<double>(
      "y_scale_at_level_1", 0.99);
    yaw_scale_at_level_1_ = declare_parameter<double>(
      "yaw_scale_at_level_1", 1.005);
    linear_stddev_per_sqrt_meter_ = declare_parameter<double>(
      "linear_stddev_per_sqrt_meter", 0.01);
    yaw_stddev_per_sqrt_meter_ = declare_parameter<double>(
      "yaw_stddev_per_sqrt_meter", 0.005);
    yaw_stddev_per_sqrt_radian_ = declare_parameter<double>(
      "yaw_stddev_per_sqrt_radian", 0.01);
    reset_translation_threshold_ = declare_parameter<double>(
      "reset_translation_threshold", 2.0);
    reset_rotation_threshold_ = declare_parameter<double>(
      "reset_rotation_threshold", 1.0);

    odom_publisher_ = create_publisher<nav_msgs::msg::Odometry>(
      output_topic_, rclcpp::QoS(20));
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      input_topic_, rclcpp::QoS(20),
      std::bind(&OdomNoiseInjector::odom_callback, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "incremental odometry noise: level=%.3f, %s -> %s, seed fixed",
      noise_level_, input_topic_.c_str(), output_topic_.c_str());
  }

private:
  void reset_to(const nav_msgs::msg::Odometry & source)
  {
    previous_true_x_ = source.pose.pose.position.x;
    previous_true_y_ = source.pose.pose.position.y;
    previous_true_yaw_ = yaw_from_quaternion(source.pose.pose.orientation);
    noisy_x_ = previous_true_x_;
    noisy_y_ = previous_true_y_;
    noisy_yaw_ = previous_true_yaw_;
    previous_stamp_ = rclcpp::Time(source.header.stamp);
    initialized_ = true;
  }

  double gaussian(double standard_deviation)
  {
    if (standard_deviation <= 0.0) {
      return 0.0;
    }
    return standard_deviation * normal_distribution_(rng_);
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr source)
  {
    const rclcpp::Time stamp(source->header.stamp);
    if (!initialized_) {
      reset_to(*source);
      publish(*source, 0.0, 0.0, 0.0);
      return;
    }

    const double true_x = source->pose.pose.position.x;
    const double true_y = source->pose.pose.position.y;
    const double true_yaw = yaw_from_quaternion(source->pose.pose.orientation);
    const double world_dx = true_x - previous_true_x_;
    const double world_dy = true_y - previous_true_y_;
    const double true_dyaw = normalize_angle(true_yaw - previous_true_yaw_);
    const double translation = std::hypot(world_dx, world_dy);
    const double dt = (stamp - previous_stamp_).seconds();

    if (dt <= 0.0 || translation > reset_translation_threshold_ ||
      std::abs(true_dyaw) > reset_rotation_threshold_)
    {
      RCLCPP_WARN(
        get_logger(),
        "odometry discontinuity detected; noisy pose was aligned to ground truth");
      reset_to(*source);
      publish(*source, 0.0, 0.0, 0.0);
      return;
    }

    // Express the true increment in the previous robot frame.
    const double c_true = std::cos(previous_true_yaw_);
    const double s_true = std::sin(previous_true_yaw_);
    const double true_forward = c_true * world_dx + s_true * world_dy;
    const double true_lateral = -s_true * world_dx + c_true * world_dy;

    if (noise_level_ == 0.0) {
      noisy_x_ = true_x;
      noisy_y_ = true_y;
      noisy_yaw_ = true_yaw;
      previous_true_x_ = true_x;
      previous_true_y_ = true_y;
      previous_true_yaw_ = true_yaw;
      previous_stamp_ = stamp;
      publish(
        *source, true_forward / dt, true_lateral / dt, true_dyaw / dt);
      return;
    }

    const double x_scale =
      1.0 + noise_level_ * (x_scale_at_level_1_ - 1.0);
    const double y_scale =
      1.0 + noise_level_ * (y_scale_at_level_1_ - 1.0);
    const double yaw_scale =
      1.0 + noise_level_ * (yaw_scale_at_level_1_ - 1.0);

    const double linear_sigma =
      noise_level_ * linear_stddev_per_sqrt_meter_ * std::sqrt(translation);
    const double yaw_sigma = noise_level_ * std::sqrt(
      yaw_stddev_per_sqrt_meter_ * yaw_stddev_per_sqrt_meter_ * translation +
      yaw_stddev_per_sqrt_radian_ * yaw_stddev_per_sqrt_radian_ *
      std::abs(true_dyaw));

    const double noisy_forward =
      x_scale * true_forward + gaussian(linear_sigma);
    const double noisy_lateral =
      y_scale * true_lateral + gaussian(linear_sigma);
    const double noisy_dyaw =
      yaw_scale * true_dyaw + gaussian(yaw_sigma);

    // Rotate the measured local chord by the current noisy heading. With level 0
    // this reconstructs the source world-frame increment exactly.
    noisy_x_ +=
      std::cos(noisy_yaw_) * noisy_forward -
      std::sin(noisy_yaw_) * noisy_lateral;
    noisy_y_ +=
      std::sin(noisy_yaw_) * noisy_forward +
      std::cos(noisy_yaw_) * noisy_lateral;
    noisy_yaw_ = normalize_angle(noisy_yaw_ + noisy_dyaw);

    previous_true_x_ = true_x;
    previous_true_y_ = true_y;
    previous_true_yaw_ = true_yaw;
    previous_stamp_ = stamp;

    publish(
      *source, noisy_forward / dt, noisy_lateral / dt, noisy_dyaw / dt);
  }

  void publish(
    const nav_msgs::msg::Odometry & source,
    double linear_x, double linear_y, double angular_z)
  {
    nav_msgs::msg::Odometry output = source;
    output.header.frame_id = odom_frame_;
    output.child_frame_id = base_frame_;
    output.pose.pose.position.x = noisy_x_;
    output.pose.pose.position.y = noisy_y_;
    output.pose.pose.orientation = quaternion_from_yaw(noisy_yaw_);

    output.twist.twist.linear.x = linear_x;
    output.twist.twist.linear.y = linear_y;
    output.twist.twist.angular.z = angular_z;
    odom_publisher_->publish(output);

    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = output.header.stamp;
    transform.header.frame_id = odom_frame_;
    transform.child_frame_id = base_frame_;
    transform.transform.translation.x = noisy_x_;
    transform.transform.translation.y = noisy_y_;
    transform.transform.translation.z = source.pose.pose.position.z;
    transform.transform.rotation = output.pose.pose.orientation;
    tf_broadcaster_->sendTransform(transform);
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string odom_frame_;
  std::string base_frame_;

  double noise_level_;
  double x_scale_at_level_1_;
  double y_scale_at_level_1_;
  double yaw_scale_at_level_1_;
  double linear_stddev_per_sqrt_meter_;
  double yaw_stddev_per_sqrt_meter_;
  double yaw_stddev_per_sqrt_radian_;
  double reset_translation_threshold_;
  double reset_rotation_threshold_;

  bool initialized_{false};
  double previous_true_x_{0.0};
  double previous_true_y_{0.0};
  double previous_true_yaw_{0.0};
  double noisy_x_{0.0};
  double noisy_y_{0.0};
  double noisy_yaw_{0.0};
  rclcpp::Time previous_stamp_{0, 0, RCL_ROS_TIME};

  std::mt19937 rng_;
  std::normal_distribution<double> normal_distribution_{0.0, 1.0};
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomNoiseInjector>());
  rclcpp::shutdown();
  return 0;
}
