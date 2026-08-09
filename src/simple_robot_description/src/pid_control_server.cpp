#include <chrono>
#include <functional>
#include <memory>
#include <cmath>


#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "geometry_msgs/msg/twist.hpp"

#include "nav_msgs/msg/odometry.hpp"

// クォータニオン変換用のヘッダ（これを追加）
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include "simple_robot_action_interfaces/action/pid.hpp"

#include "PIDclass.h"


using namespace std::chrono_literals;


class PIDControlServer final : public rclcpp::Node {
public:
    using PIDAction = simple_robot_action_interfaces::action::PID;
    using GoalHandlePID = rclcpp_action::ServerGoalHandle<PIDAction>;
    using Twist = geometry_msgs::msg::Twist;
    using OdomMsg = nav_msgs::msg::Odometry;


    PIDControlServer() : rclcpp::Node("pid_control_server") {
        timer_ = this->create_wall_timer(100ms, std::bind(&PIDControlServer::control_cycle, this));

        cmd_vel_pub_ = this->create_publisher<Twist>("cmd_vel", 10);
        odom_sub_ = this->create_subscription<OdomMsg>("odom", 10, std::bind(&PIDControlServer::odom_callback, this, std::placeholders::_1));

        using namespace std::placeholders;

        action_server_ = rclcpp_action::create_server<PIDAction>(
            this,
            "pid_control",
            std::bind(&PIDControlServer::handle_goal, this, _1, _2),
            std::bind(&PIDControlServer::handle_cancel, this, _1),
            std::bind(&PIDControlServer::handle_accepted, this, _1));
    }
private:
    void odom_callback(const OdomMsg::SharedPtr msg) {
        // オドメトリ情報を取得して、必要に応じて処理する
        double x = msg->pose.pose.position.x;
        double y = msg->pose.pose.position.y;

        // クォータニオンからオイラー角（yaw）を計算
        tf2::Quaternion q(
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z,
            msg->pose.pose.orientation.w
        );
        tf2::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);
        current_x_ = x;
        current_y_ = y;
        current_yaw_ = yaw;
        odom_received_ = true;
        // RCLCPP_INFO(this->get_logger(), "Position: (%.2f, %.2f), Yaw: %.2f, Linear Vel_Rotate: %.2f", x, y, yaw, vel_yaw);
    }

    rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID &, std::shared_ptr<const PIDAction::Goal> goal) {
        if (!odom_received_){
            return rclcpp_action::GoalResponse::REJECT;
        }
        if (active_goal_){
            return rclcpp_action::GoalResponse::REJECT;
        }

        RCLCPP_INFO(this->get_logger(), "goal: x:%.2f, y:%.2f, yaw:%.2f",
        goal->ref_x, goal->ref_y, goal->ref_yaw);
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }
    
    rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandlePID>) {
        RCLCPP_INFO(this->get_logger(), "Received request to cancel goal");
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void handle_accepted(const std::shared_ptr<GoalHandlePID> goal_handle) {
        active_goal_ = goal_handle;
        const auto goal = goal_handle->get_goal();
        ref_x_   = goal->ref_x;
        ref_y_   = goal->ref_y;
        ref_yaw_ = goal->ref_yaw;

        pid_move_x_.PIDinit(ref_x_, current_x_);
        pid_move_y_.PIDinit(ref_y_, current_y_);
        const double diff_yaw = std::atan2(std::sin(ref_yaw_ - current_yaw_), std::cos(ref_yaw_ - current_yaw_));
        pid_move_yaw_.PIDinit(0.0, -diff_yaw);
    }

    void control_cycle() {
        auto msg = Twist();

        if(!active_goal_){
            cmd_vel_pub_->publish(msg);
            return;
        }
        if (active_goal_->is_canceling()) {
            auto result = std::make_shared<PIDAction::Result>();
            result->res_x = current_x_;
            result->res_y = current_y_;
            result->res_yaw = current_yaw_;

            cmd_vel_pub_->publish(msg);
            active_goal_->canceled(result);
            active_goal_.reset();
            return;
        }

        const double diff_x = ref_x_ - current_x_;
        const double diff_y = ref_y_ - current_y_;
        const double diff_yaw = std::atan2(std::sin(ref_yaw_ - current_yaw_), std::cos(ref_yaw_ - current_yaw_));



        double vx_world = pid_move_x_.getCmd(ref_x_, current_x_, 2.0);
        double vy_world = pid_move_y_.getCmd(ref_y_, current_y_, 2.0);

        msg.linear.x =  vx_world * std::cos(current_yaw_) + vy_world * std::sin(current_yaw_);
        msg.linear.y = -vx_world * std::sin(current_yaw_) + vy_world * std::cos(current_yaw_);
        msg.angular.z = pid_move_yaw_.getCmd(0.0, -diff_yaw, 2.0);

        auto feedback = std::make_shared<PIDAction::Feedback>();

        feedback->now_x   = current_x_;
        feedback->now_y   = current_y_;
        feedback->now_yaw = current_yaw_;
        active_goal_->publish_feedback(feedback);

        constexpr double position_tolerance = 0.1;
        constexpr double yaw_tolerance = 0.1;

        const bool reached =
            std::hypot(diff_x, diff_y) < position_tolerance &&
            std::abs(diff_yaw) < yaw_tolerance;
        
        if(reached){
            auto msg = Twist();
            cmd_vel_pub_->publish(msg);
            auto result = std::make_shared<PIDAction::Result>();
            result->res_x = current_x_;
            result->res_y = current_y_;
            result->res_yaw = current_yaw_;

            active_goal_->succeed(result);
            active_goal_.reset();
            return;
        }
        cmd_vel_pub_->publish(msg);
    }

    rclcpp_action::Server<PIDAction>::SharedPtr action_server_;
    std::shared_ptr<GoalHandlePID> active_goal_;

    bool odom_received_ = false;
    rclcpp::TimerBase::SharedPtr timer_;
    double ref_x_ = 0.0;
    double ref_y_ = 0.0;
    double ref_yaw_ = 0.0;

    double current_x_ = 0.0; // 現在のx座標
    double current_y_ = 0.0; // 現在のy座標
    double current_yaw_ = 0.0; // 現在のyaw角（ラジアン）
    PID pid_move_x_;
    PID pid_move_y_;
    PID pid_move_yaw_;
    rclcpp::Publisher<Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Subscription<OdomMsg>::SharedPtr odom_sub_;
};


int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PIDControlServer>());
    rclcpp::shutdown();
    return 0;
}