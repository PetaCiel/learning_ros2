#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "nav_msgs/msg/odometry.hpp"

// クォータニオン変換用のヘッダ（これを追加）
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/string.hpp"

#include "PIDclass.h"

using namespace std::chrono_literals;

/*
変更点
コンソールで入力するように変更
また今後はシーケンス処理、単独処理を入れて、コマンドで処理できることを確認
今学んだことをより加えてみる、yaml形式だったらデータを詰め込めるはず
時間とか、速度とか
どのようにすれば、センサレスでの差動2輪を動かせるか、考えてみよう

*/

/*
seq
str
turn
curve

*/

class PIDSubControll : public rclcpp::Node {
public:
    // コンストラクタ（初期化処理）
    PIDSubControll() : Node("pid_sub_controll"){
        
        // /cmd_vel トピックのパブリッシャーを作成（キューサイズ: 10）
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
        turtle1_cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel", 10);
        pid_goal_sub_ = this->create_subscription<geometry_msgs::msg::Twist>("pid_goal", 10, std::bind(&PIDSubControll::pid_callback, this, std::placeholders::_1));
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("odom", 10, std::bind(&PIDSubControll::odom_callback, this, std::placeholders::_1));


        // 0.1秒（100ms）ごとに実行されるタイマーを作成（10Hz周期）
        timer_ = this->create_wall_timer(100ms, std::bind(&PIDSubControll::timer_callback, this));

        pid_rotate_.PIDinit(0.0,0.0);
        
        RCLCPP_INFO(this->get_logger(), "PID開始");
    }

private:

    void pid_callback(const geometry_msgs::msg::Twist::SharedPtr msg){
        ref_linear_x = msg->linear.x;
        ref_angular_z = msg->angular.z;
    }
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        // オドメトリ情報を取得して、必要に応じて処理する
        double x = msg->pose.pose.position.x;
        double y = msg->pose.pose.position.y;
        double vel_x = msg->twist.twist.linear.x;
        double vel_yaw = msg->twist.twist.angular.z;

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

        // RCLCPP_INFO(this->get_logger(), "Position: (%.2f, %.2f), Yaw: %.2f, Linear Vel_Rotate: %.2f", x, y, yaw, vel_yaw);
    }

    
    // 定期実行されるコールバック関数（ここにシーケンス制御のロジックを書く）
    void timer_callback() {
        auto msg = geometry_msgs::msg::Twist();
        const double dt = 0.1; // 周期は0.1秒
        double time_st = 2.0;
        double time_tr = 2.0;
        double time_cr = 2.0;
        double rotate_thr = 0.1; // 旋回の閾値（ラジアン）

        msg.linear.x = 0.0; //移動速度は0.0, 回転制御により
        msg.angular.z = pid_rotate_.getCmd(ref_angular_z, current_yaw_, 3.0); // 目標角度は0.0ラジアン、最大角速度は3.0ラジアン/秒
        

        if (std::abs(current_yaw_ - ref_angular_z) < rotate_thr) {
            msg.linear.x = 0.0;
            msg.angular.z = 0.0;
        }

        // 計算した速度コマンドをGazebo（または実機）へ送信
        cmd_vel_pub_->publish(msg);
        turtle1_cmd_vel_pub_->publish(msg);
    }

    // メンバ変数の定義（状態はすべてクラス内にカプセル化）
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr turtle1_cmd_vel_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_msg_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr pid_goal_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    double ref_linear_x;
    double ref_angular_z;
    double current_x_; // 現在のx座標
    double current_y_; // 現在のy座標
    double current_yaw_; // 現在のyaw角（ラジアン）

    double pid_rotate_Kp = 1.0; // PID制御の比例ゲイン
    double pid_rotate_Ki = 0.0; // PID制御の積分ゲイン
    double pid_rotate_Kd = 0.1; // PID制御の微分ゲイン
    double pid_rotate_int_time = 0.1; // PID制御の積分時間
    // PID pid_rotate_(pid_rotate_Kp, pid_rotate_Ki, pid_rotate_Kd, pid_rotate_int_time); // PID制御用のインスタンス（パラメータは適宜調整）
    PID pid_rotate_; // PID制御用のインスタンス（パラメータは適宜調整）
};


int main(int argc, char * argv[]) {
    // ROS2の初期化
    rclcpp::init(argc, argv);
    // ノードの生成と実行（スピン開始）
    rclcpp::spin(std::make_shared<PIDSubControll>());
    // シャットダウン処理
    rclcpp::shutdown();
    return 0;
}