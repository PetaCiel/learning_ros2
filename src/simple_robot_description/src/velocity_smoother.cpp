#include <chrono>
#include <memory>
#include <mutex>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

using namespace std::chrono_literals;

class VelocitySmoother : public rclcpp::Node
{
public:
  VelocitySmoother() : Node("velocity_smoother")
  {
    // GazeboのPlanar Moveへ平滑化された速度をPublish
    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/gazebo_cmd_vel", 10);
    
    // ユーザーからの目標速度を受信
    sub_cmd_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&VelocitySmoother::cmd_cb, this, std::placeholders::_1));

    timer_ = this->create_wall_timer(
      20ms, std::bind(&VelocitySmoother::control_loop, this)); // 50Hzで更新

    // 加速度制限 (m/s^2, rad/s^2) - 小さいほど動き出し・停止が重たく（慣性が大きく）なります
    accel_lim_x_ = 0.5;
    accel_lim_y_ = 0.5;
    accel_lim_th_ = 1.0;
  }

private:
  void cmd_cb(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    target_vel_ = *msg;
  }

  // 現在速度を目標速度に向けて、加速度制限の範囲内で1ステップ進める
  double step_velocity(double current, double target, double accel_limit, double dt)
  {
    double step = accel_limit * dt;
    if (target > current) {
      return std::min(target, current + step);
    } else if (target < current) {
      return std::max(target, current - step);
    }
    return current;
  }

  void control_loop()
  {
    std::lock_guard<std::mutex> lock(mutex_);

    double dt = 0.02; // 20ms

    current_vel_.linear.x = step_velocity(current_vel_.linear.x, target_vel_.linear.x, accel_lim_x_, dt);
    current_vel_.linear.y = step_velocity(current_vel_.linear.y, target_vel_.linear.y, accel_lim_y_, dt);
    current_vel_.angular.z = step_velocity(current_vel_.angular.z, target_vel_.angular.z, accel_lim_th_, dt);

    publisher_->publish(current_vel_);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_;
  rclcpp::TimerBase::SharedPtr timer_;

  geometry_msgs::msg::Twist target_vel_;
  geometry_msgs::msg::Twist current_vel_;
  std::mutex mutex_;
  
  double accel_lim_x_;
  double accel_lim_y_;
  double accel_lim_th_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VelocitySmoother>());
  rclcpp::shutdown();
  return 0;
}
