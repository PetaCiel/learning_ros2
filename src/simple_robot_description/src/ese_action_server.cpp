#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"


#include "geometry_msgs/msg/twist.hpp"

#include "nav_msgs/msg/odometry.hpp"

//snake case.hppをincludeする
#include "simple_robot_msgs/msg/ese_action.hpp"
// クォータニオン変換用のヘッダ（これを追加）
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include "PIDclass.h"


using namespace std::chrono_literals;
using EseActionMsg = simple_robot_msgs::msg::EseAction;
using Twist = geometry_msgs::msg::Twist;
using OdomMsg = nav_msgs::msg::Odometry;
using StrMsg = std_msgs::msg::String;

class EseAction final : public rclcpp::Node {
public:
    EseAction() : rclcpp::Node("ese_action") {
        timer_ = this->create_wall_timer(std::chrono::milliseconds(100), std::bind(&EseAction::timer_callback, this));
        cmd_vel_pub_ = this->create_publisher<Twist>("cmd_vel", 10);
        odom_sub_ = this->create_subscription<OdomMsg>("odom", 10, std::bind(&EseAction::odom_callback, this, std::placeholders::_1));

        cmd_msg_sub_ = this->create_subscription<EseActionMsg>("cmd_ref", 10, std::bind(&EseAction::cmd_callback, this, std::placeholders::_1));
        cmd_msg_pub_ = this->create_publisher<StrMsg>("cmd_reach", 10);

        pid_move_x_.PIDinit(ref_x_, current_x_);
        pid_move_y_.PIDinit(ref_y_, current_y_);
        const double diff_yaw = std::atan2(std::sin(ref_yaw_ - current_yaw_), std::cos(ref_yaw_ - current_yaw_));
        pid_move_yaw_.PIDinit(0.0, -diff_yaw);
    }

    ~EseAction() {
        action_stop();
        // Destructor
    }

    void action_stop(){
        if (stopped_) {
            return; // すでに停止済みの場合は何もしない
        }

        stopped_ = true;
        is_active_ = false;

        auto msg = Twist();
        cmd_vel_pub_->publish(msg);
        RCLCPP_INFO(this->get_logger(), "Action stopped. aaa");
    }

private:
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<EseActionMsg>::SharedPtr cmd_msg_sub_;
    rclcpp::Publisher<StrMsg>::SharedPtr cmd_msg_pub_;
    rclcpp::Publisher<Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Subscription<OdomMsg>::SharedPtr odom_sub_;
    bool is_active_ = false;    //active管理
    bool odom_received_ = false;

    double ref_x_ = 0.0;    // 目標のx座標
    double ref_y_ = 0.0;    // 目標のy座標
    double ref_yaw_ = 0.0;  // 目標のyaw角(rad)

    double current_x_ = 0.0; // 現在のx座標
    double current_y_ = 0.0; // 現在のy座標
    double current_yaw_ = 0.0; // 現在のyaw(rad)
    PID pid_move_x_;
    PID pid_move_y_;
    PID pid_move_yaw_;

    bool stopped_ = false; // 停止フラグ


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


    void cmd_callback(const EseActionMsg::SharedPtr msg) {
        if (is_active_ == false) {
            is_active_ = true;
            ref_x_ = msg->ref_x;
            ref_y_ = msg->ref_y;
            ref_yaw_ = msg->ref_yaw;
        }
    }

    void timer_callback() {
        auto msg = Twist();
        if (!is_active_) {
            return;
        }
        if (!odom_received_) {
            RCLCPP_WARN(this->get_logger(), "Waiting for odometry data...");
            msg.linear.x = 0.0;
            msg.linear.y = 0.0;
            msg.angular.z = 0.0;
            cmd_vel_pub_->publish(msg);
            return;
        }

        //以降、acrive=true
        //計算・制御
        const double diff_x = ref_x_ - current_x_;
        const double diff_y = ref_y_ - current_y_;
        const double diff_yaw = std::atan2(std::sin(ref_yaw_ - current_yaw_), std::cos(ref_yaw_ - current_yaw_));
        double vx_world = pid_move_x_.getCmd(ref_x_, current_x_, 2.0);
        double vy_world = pid_move_y_.getCmd(ref_y_, current_y_, 2.0);

        msg.linear.x =  vx_world * std::cos(current_yaw_) + vy_world * std::sin(current_yaw_);
        msg.linear.y = -vx_world * std::sin(current_yaw_) + vy_world * std::cos(current_yaw_);
        msg.angular.z = pid_move_yaw_.getCmd(0.0, -diff_yaw, 2.0);

        constexpr double position_tolerance = 0.1;
        constexpr double yaw_tolerance = 0.1;

        const bool reached =
            std::hypot(diff_x, diff_y) < position_tolerance &&
            std::abs(diff_yaw) < yaw_tolerance;
        
        if(reached){
            //速度は0に落とす
            auto msg = Twist();
            cmd_vel_pub_->publish(msg);

            //目標通知
            auto success_msg = StrMsg();
            success_msg.data = "success";
            cmd_msg_pub_->publish(success_msg);
            is_active_ = false;

            RCLCPP_INFO(this->get_logger(), "Reached target: (%.2f, %.2f), Yaw: %.2f", current_x_, current_y_, current_yaw_);
            return;
        }
        cmd_vel_pub_->publish(msg);
    }
};


int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<EseAction>();
    rclcpp::spin(node);
    node->action_stop();
    rclcpp::shutdown();
    return 0;
}