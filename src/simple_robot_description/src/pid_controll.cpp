#include <chrono>
#include <functional>
#include <memory>
#include <string>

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

// 状態（ステート）の定義
enum class RobotState {
    IDLE,
    STRAIGHT,
    TURN,
    CURVE,
    STOP
};

class SimpleTimerDriver : public rclcpp::Node {
public:
    // コンストラクタ（初期化処理）
    SimpleTimerDriver() : Node("simple_timer_driver"), current_state_(RobotState::IDLE), state_timer_(0.0) {
        
        // /cmd_vel トピックのパブリッシャーを作成（キューサイズ: 10）
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
        turtle1_cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel", 10);
        cmd_msg_sub_ = this->create_subscription<std_msgs::msg::String>("cmd_msg", 10, std::bind(&SimpleTimerDriver::cmd_callback, this, std::placeholders::_1));

        // 0.1秒（100ms）ごとに実行されるタイマーを作成（10Hz周期）
        timer_ = this->create_wall_timer(100ms, std::bind(&SimpleTimerDriver::timer_callback, this));
        
        RCLCPP_INFO(this->get_logger(), "簡易タイマードライバーを起動");
    }

private:


    void cmd_callback(const std_msgs::msg::String::SharedPtr msg){
        if (current_state_ == RobotState::IDLE){
            if (msg->data == "str"){
                current_state_ = RobotState::STRAIGHT;
                state_timer_ = 0.0;
                RCLCPP_INFO(this->get_logger(), "str");
            }
            else if (msg->data == "trn"){
                current_state_ = RobotState::TURN;
                state_timer_ = 0.0;
                RCLCPP_INFO(this->get_logger(), "TURN");
            }
            else if (msg->data == "cuv"){
                current_state_ = RobotState::CURVE;
                state_timer_ = 0.0;
                RCLCPP_INFO(this->get_logger(), "cuv");
            }
            else if (msg->data == ""){
                current_state_ = RobotState::STOP;
                state_timer_ = 0.0;
                RCLCPP_INFO(this->get_logger(), "STOP");
            }

        }
    }

    // 定期実行されるコールバック関数（ここにシーケンス制御のロジックを書く）
    void timer_callback() {
        auto msg = geometry_msgs::msg::Twist();
        const double dt = 0.1; // 周期は0.1秒
        state_timer_ += dt;
        double time_st = 2.0;
        double time_tr = 2.0;
        double time_cr = 2.0;

        switch (current_state_) {
            case RobotState::IDLE:
                msg.linear.x = 0.0;
                msg.angular.z = 0.0;
                RCLCPP_INFO(this->get_logger(), "IDLE");
                break;
                
            case RobotState::STRAIGHT:
                // 【直進】秒速0.2mで前進
                msg.linear.x = 1.0;
                msg.angular.z = 0.0;
                // 3.0秒経過したら次の状態へ
                if (state_timer_ >= time_st) {
                    current_state_ = RobotState::IDLE;
                    state_timer_ = 0.0; // タイマーをリセット
                    // RCLCPP_INFO(this->get_logger(), "%f秒直進しました。超信地旋回に移行します。",time_st);
                }
                break;

            case RobotState::TURN:
                // 【超信地旋回】毎秒0.5ラジアンで左旋回
                msg.linear.x = 0.0;
                msg.angular.z = 2.0;

                // 4.0秒経過したら次の状態へ
                if (state_timer_ >= time_tr) {
                    current_state_ = RobotState::IDLE;
                    state_timer_ = 0.0;
                    // RCLCPP_INFO(this->get_logger(), "%f秒旋回しました。移動しながらの回転に移行します。",time_tr);
                }
                break;

            case RobotState::CURVE:
                // 【移動しながら回転】前進しながら緩やかに右旋回
                msg.linear.x = 1.0;
                msg.angular.z = -2.0;
                
                // 4.0秒経過したら停止へ
                if (state_timer_ >= time_cr) {
                    current_state_ = RobotState::IDLE;
                    state_timer_ = 0.0;
                    // RCLCPP_INFO(this->get_logger(), "%f秒曲線移動しました。停止します。",time_cr);
                }
                break;

            case RobotState::STOP:
                // 【停止】速度をすべて0にする
                msg.linear.x = 0.0;
                msg.angular.z = 0.0;
                break;
        }

        // 計算した速度コマンドをGazebo（または実機）へ送信
        cmd_vel_pub_->publish(msg);
        turtle1_cmd_vel_pub_->publish(msg);
    }

    // メンバ変数の定義（状態はすべてクラス内にカプセル化）
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr turtle1_cmd_vel_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_msg_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    RobotState current_state_;
    double state_timer_; // 各ステートの経過時間を記録する変数
};


int main(int argc, char * argv[]) {
    // ROS2の初期化
    rclcpp::init(argc, argv);
    // ノードの生成と実行（スピン開始）
    rclcpp::spin(std::make_shared<SimpleTimerDriver>());
    // シャットダウン処理
    rclcpp::shutdown();
    return 0;
}