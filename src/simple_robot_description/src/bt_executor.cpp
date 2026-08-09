#include <chrono>
#include <thread>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/behavior_tree.h"
#include <ament_index_cpp/get_package_share_directory.hpp> // 追加: パス取得用
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include "PIDclass.h"

using namespace std::chrono_literals;


class MoveNode : public BT::StatefulActionNode {
public:
    MoveNode(const std::string& name, const BT::NodeConfiguration& config, const rclcpp::Node::SharedPtr& node)
        : BT::StatefulActionNode(name, config), node_(node) {
        cmd_vel_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    }
        
    static BT::PortsList providedPorts() {

        return { 
            BT::InputPort<double>("time"),  //timeを入力として受け取る
            BT::InputPort<double>("speed") //speedを入力として受け取る
        };
    }

    BT::NodeStatus onStart() override {
        if (!getInput("time", move_time_)) {
            throw BT::RuntimeError("missing required input [time]");
        }
        if (!getInput("speed", speed_)) {
            throw BT::RuntimeError("missing required input [speed]");
        }
        start_time_ = node_->now().seconds();
        cmd.linear.x = speed_;
        cmd.angular.z = 0.0;
        cmd_vel_pub_->publish(cmd);

        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        if ((node_->now().seconds() - start_time_) >= move_time_) {
            cmd.linear.x = 0.0;
            cmd.angular.z = 0.0;
            cmd_vel_pub_->publish(cmd);
            std::cout << "[Move] 移動終了" << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::RUNNING;
    }
    void onHalted() override {
        cmd.linear.x = 0.0;
        cmd_vel_pub_->publish(cmd);
    }

private:
    double start_time_;
    double speed_ = 2.0;
    double move_time_;
    geometry_msgs::msg::Twist cmd;
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;    
};



class RotatePIDNode : public BT::StatefulActionNode {
public:
    RotatePIDNode(const std::string& name, const BT::NodeConfiguration& config, const rclcpp::Node::SharedPtr& node)
        : BT::StatefulActionNode(name, config), node_(node) {
        cmd_vel_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
        odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>("odom", 10, std::bind(&RotatePIDNode::odom_callback, this, std::placeholders::_1));
        
    }

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        // オドメトリ情報を取得して、必要に応じて処理する
        double x = msg->pose.pose.position.x;
        double y = msg->pose.pose.position.y;
        // double vel_x = msg->twist.twist.linear.x;
        // double vel_yaw = msg->twist.twist.angular.z;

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
    
    static BT::PortsList providedPorts() {

        return { 
            BT::InputPort<double>("rad") //speedを入力として受け取る
        };
    }

    BT::NodeStatus onStart() override {
        if (!getInput("rad", ref_angular_z)) {
            throw BT::RuntimeError("missing required input [rad]");
        }
        pid_rotate_.PIDinit(0.0,0.0);

        cmd.linear.x = 0.0;
        cmd.angular.z = 0.0;
        cmd_vel_pub_->publish(cmd);

        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        double rotate_thr = 0.1; // 旋回の閾値（ラジアン）
        if (std::abs(current_yaw_ - ref_angular_z) < rotate_thr) {
            cmd.linear.x = 0.0;
            cmd.angular.z = 0.0;
            cmd_vel_pub_->publish(cmd);
            std::cout << "[RotatePID] 移動終了" << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        rotate_cmd = pid_rotate_.getCmd(ref_angular_z, current_yaw_, 3.0); // 最大角速度は3.0ラジアン/秒
        cmd.angular.z = rotate_cmd;
        cmd_vel_pub_->publish(cmd);
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override {
        cmd.angular.z = 0.0;
        cmd_vel_pub_->publish(cmd);
    }

private:
    double ref_angular_z;
    double rotate_cmd;
    double current_x_;
    double current_y_;
    double current_yaw_;
    geometry_msgs::msg::Twist cmd;
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;    
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    PID pid_rotate_; // PID制御用のインスタンス（パラメータは適宜調整）
};


class MovePIDNode : public BT::StatefulActionNode {
public:
    MovePIDNode(const std::string& name, const BT::NodeConfiguration& config, const rclcpp::Node::SharedPtr& node)
        : BT::StatefulActionNode(name, config), node_(node) {
        cmd_vel_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
        odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>("odom", 10, std::bind(&MovePIDNode::odom_callback, this, std::placeholders::_1));    }

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        // オドメトリ情報を取得して、必要に応じて処理する
        double x = msg->pose.pose.position.x;
        double y = msg->pose.pose.position.y;
        // double vel_x = msg->twist.twist.linear.x;
        // double vel_yaw = msg->twist.twist.angular.z;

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
    
    static BT::PortsList providedPorts() {

        return { 
            BT::InputPort<double>("x"),
            BT::InputPort<double>("y") 
        };
    }

    BT::NodeStatus onStart() override {
        if (!getInput("x", ref_x)) {
            throw BT::RuntimeError("missing required input [ref_x]");
        }
        if (!getInput("y", ref_y)) {
            throw BT::RuntimeError("missing required input [ref_y]");
        }
        pid_move_.PIDinit(0.0,0.0);
        pid_rotate_.PIDinit(0.0,0.0);

        cmd.linear.x = 0.0;
        cmd.angular.z = 0.0;
        cmd_vel_pub_->publish(cmd);

        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        double move_thr = 0.3; // 移動しきい値
        double rotate_thr = 0.1; // 旋回の閾値（ラジアン）
        double diff_x = ref_x - current_x_;
        double diff_y = ref_y - current_y_;
        double ref_linear = std::sqrt(diff_x*diff_x + diff_y*diff_y);
        double ref_ang = std::atan2(diff_y,diff_x);

        double angle_error = ref_ang - current_yaw_;
        angle_error = std::atan2(std::sin(angle_error),std::cos(angle_error));
        // double linear_cmd = 1.5; // 最大角速度は3.0ラジアン/秒
        double linear_cmd = pid_move_.getCmd(ref_linear,0.0,1.0);
        double angular_cmd = pid_rotate_.getCmd(angle_error, 0.0, 2.0);
        cmd.linear.x = linear_cmd;
        cmd.angular.z = angular_cmd;

        // if (std::abs(current_yaw_ - ref_ang) < rotate_thr){
        //     cmd.angular.z = 0.0;
        //     cmd_vel_pub_->publish(cmd);
        // }

        if (ref_linear < move_thr){
            cmd.linear.x = 0.0;
            cmd_vel_pub_->publish(cmd);
            std::cout << "[MovePID] 移動終了" << std::endl;
            return BT::NodeStatus::SUCCESS;
        }

        cmd_vel_pub_->publish(cmd);
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override {
        cmd.linear.x = 0.0;
        cmd.angular.z = 0.0;
        cmd_vel_pub_->publish(cmd);
    }

private:
    double ref_x;
    double ref_y;
    double current_x_;
    double current_y_;
    double current_yaw_;
    geometry_msgs::msg::Twist cmd;
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;    
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    PID pid_rotate_; // PID制御用のインスタンス（パラメータは適宜調整）
    PID pid_move_; // PID制御用のインスタンス（パラメータは適宜調整）
};


class RotateNode : public BT::StatefulActionNode {
public:
    RotateNode(const std::string& name, const BT::NodeConfiguration& config, const rclcpp::Node::SharedPtr& node)
        : BT::StatefulActionNode(name, config), node_(node) {
        cmd_vel_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    }
        
    static BT::PortsList providedPorts() {

        return { 
            BT::InputPort<double>("time"),  //timeを入力として受け取る
            BT::InputPort<double>("speed") //speedを入力として受け取る
        };
    }

    BT::NodeStatus onStart() override {
        if (!getInput("time", move_time_)) {
            throw BT::RuntimeError("missing required input [time]");
        }
        if (!getInput("speed", speed_)) {
            throw BT::RuntimeError("missing required input [speed]");
        }
        start_time_ = node_->now().seconds();
        cmd.angular.z = speed_;
        cmd_vel_pub_->publish(cmd);

        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        if ((node_->now().seconds() - start_time_) >= move_time_) {
            cmd.angular.z = 0.0;
            cmd_vel_pub_->publish(cmd);
            std::cout << "[Rotate] 移動終了" << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::RUNNING;
    }
    void onHalted() override {
        cmd.angular.z = 0.0;
        cmd_vel_pub_->publish(cmd);
    }

private:
    double start_time_;
    double speed_ = 2.0;
    double move_time_;
    geometry_msgs::msg::Twist cmd;
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;    
};


// ==========================================
// 2. カスタムBTノード: レーダー回転
// ==========================================
// class SpinRadarNode : public BT::SyncActionNode {
// public:
//     // ROS2のノードポインタを受け取るためにコンストラクタを拡張
//     SpinRadarNode(const std::string& name, const BT::NodeConfiguration& config, rclcpp::Node::SharedPtr node)
//         : BT::SyncActionNode(name, config), ros_node_(node) {
//         // パブリッシャの作成
//         cmd_pub_ = ros_node_->create_publisher<std_msgs::msg::Float64MultiArray>("/radar_controller/commands", 10);
//     }

//     static BT::PortsList providedPorts() {
//         return { BT::InputPort<double>("duration") };
//     }

//     BT::NodeStatus tick() override {
//         double duration = 0.0;
//         getInput("duration", duration);

//         std::cout << "[SpinRadar] レーダー回転開始 (" << duration << "秒)" << std::endl;

//         // 回転コマンドの送信
//         auto msg = std_msgs::msg::Float64MultiArray();
//         msg.data.push_back(5.0); // 5.0 rad/s
//         cmd_pub_->publish(msg);

//         // 指定時間待機（同期ブロック）
//         std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(duration * 1000)));

//         // 停止コマンドの送信
//         msg.data[0] = 0.0;
//         cmd_pub_->publish(msg);
        
//         std::cout << "[SpinRadar] レーダー回転終了" << std::endl;
//         return BT::NodeStatus::SUCCESS;
//     }

// private:
//     rclcpp::Node::SharedPtr ros_node_;
//     rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr cmd_pub_;
// };

// ==========================================
// メイン処理: BTの構築と実行
// ==========================================
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("bt_executor_node");

    BT::BehaviorTreeFactory factory;

    // 1. ノードの登録
    // factory.registerNodeType<Move>("Move"); // Moveの登録
    factory.registerBuilder<MoveNode>(
        "Move",
        [node](const std::string& name,
            const BT::NodeConfiguration& config)
        {
            return std::make_unique<MoveNode>(
                name,
                config,
                node);
        });

    factory.registerBuilder<RotateNode>(
        "Rotate",
        [node](const std::string& name,
            const BT::NodeConfiguration& config)
        {
            return std::make_unique<RotateNode>(
                name,
                config,
                node);
        });

    factory.registerBuilder<RotatePIDNode>(
        "RotatePID",
        [node](const std::string& name,
            const BT::NodeConfiguration& config)
        {
            return std::make_unique<RotatePIDNode>(
                name,
                config,
                node);
        });

    factory.registerBuilder<MovePIDNode>(
        "MovePID",
        [node](const std::string& name,
            const BT::NodeConfiguration& config)
        {
            return std::make_unique<MovePIDNode>(
                name,
                config,
                node);
        });
        
    // factory.registerNodeType<Rotate>("Rotate"); // rotateの登録

    // 2. XMLファイルからツリーを生成
    // パッケージのインストール先(share)からXMLの絶対パスを動的に取得する
    std::string package_share_directory = ament_index_cpp::get_package_share_directory("simple_robot_description");
    std::string xml_path = package_share_directory + "/config/w3_simple_moverotatePID.xml";
    
    std::cout << "読み込むXMLのパス: " << xml_path << std::endl;
    auto tree = factory.createTreeFromFile(xml_path);

    // 3. ツリーの実行 (Tick)
    std::cout << "--- BT実行開始 ---" << std::endl;
    
    // ツリー全体がSUCCESSかFAILUREを返すまでTickを回し続ける
    while( rclcpp::ok() ) {
        tree.tickRoot();
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(50ms); // ループを遅らせる
    }

    std::cout << "--- BT実行終了 ---" << std::endl;

    rclcpp::shutdown();
    return 0;
}