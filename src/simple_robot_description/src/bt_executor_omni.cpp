#include <chrono>
#include <thread>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/behavior_tree.h"
#include <ament_index_cpp/get_package_share_directory.hpp> // 追加: パス取得用

#include "simple_robot_action_interfaces/action/pid.hpp"
#include "simple_robot_msgs/msg/ese_action.hpp"

#include "std_msgs/msg/string.hpp"

#include "std_msgs/msg/int32.hpp"

using namespace std::chrono_literals;

using StrMsg = std_msgs::msg::String;
using EseActionMsg = simple_robot_msgs::msg::EseAction;
using IntMsg = std_msgs::msg::Int32;


class NavIdNode : public BT::StatefulActionNode {
public:
    NavIdNode(const std::string& name, const BT::NodeConfiguration& config, const rclcpp::Node::SharedPtr& node)
        : BT::StatefulActionNode(name, config), node_(node) {
            cmd_path_pub_ = node_->create_publisher<IntMsg>("/cmd_path", 10);
            path_reach_sub_ = node_->create_subscription<StrMsg>("/path_reach", 10, std::bind(&NavIdNode::reach_callback, this, std::placeholders::_1));
        }

    static BT::PortsList providedPorts() {
        return { 
            BT::InputPort<double>("PathId")
        };
    }
    BT::NodeStatus onStart() override {
        is_success = false;
        int path_id;
        if (!getInput("PathId", path_id)){
            throw BT::RuntimeError("missing required input !");
        }
        cmd.data = path_id;
        cmd_path_pub_->publish(cmd);
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        if(is_success == true){
            std::cout << "[EseAction] 移動終了" << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override {
        ;
    }

private:
    IntMsg cmd;
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<IntMsg>::SharedPtr cmd_path_pub_;
    rclcpp::Subscription<StrMsg>::SharedPtr path_reach_sub_;
    
    bool is_success = false;
    void reach_callback(const StrMsg::SharedPtr msg) {
        if (msg->data == "reach"){
            is_success = true;
            return;
        }
    }
};


class EsePIDNode : public BT::StatefulActionNode {
public:
    EsePIDNode(const std::string& name, const BT::NodeConfiguration& config, const rclcpp::Node::SharedPtr& node)
        : BT::StatefulActionNode(name, config), node_(node) {
        cmd_msg_pub_ = node_->create_publisher<EseActionMsg>("cmd_ref", 10);
        cmd_msg_sub_ = node_->create_subscription<StrMsg>("cmd_reach", 10, std::bind(&EsePIDNode::cmd_callback, this, std::placeholders::_1));
        }

    static BT::PortsList providedPorts() {
        return { 
            BT::InputPort<double>("x"),
            BT::InputPort<double>("y"),
            BT::InputPort<double>("yaw")
        };
    }
    BT::NodeStatus onStart() override {
        is_success = false;
        double ref_x, ref_y, ref_yaw;
        if (!getInput("x", ref_x) || !getInput("y", ref_y) || !getInput("yaw", ref_yaw)){
            throw BT::RuntimeError("missing required input !");
        }
        cmd.ref_x = ref_x;
        cmd.ref_y = ref_y;
        cmd.ref_yaw = ref_yaw;
        cmd_msg_pub_->publish(cmd);
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        if(is_success == true){
            std::cout << "[EseAction] 移動終了" << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override {
        ;
    }

private:
    EseActionMsg cmd;
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<EseActionMsg>::SharedPtr cmd_msg_pub_;
    rclcpp::Subscription<StrMsg>::SharedPtr cmd_msg_sub_;
    
    bool is_success = false;
    void cmd_callback(const StrMsg::SharedPtr msg) {
        if (msg->data == "success"){
            is_success = true;
            return;
        }
    }
};


class MoveRotatePIDNode : public BT::StatefulActionNode {
    using PIDAction = simple_robot_action_interfaces::action::PID;
    using GoalHandlePID = rclcpp_action::ClientGoalHandle<PIDAction>;
public:
    MoveRotatePIDNode(const std::string& name, const BT::NodeConfiguration& config, const rclcpp::Node::SharedPtr& node)
        : BT::StatefulActionNode(name, config) {
            action_client_ = rclcpp_action::create_client<PIDAction>(node, "pid_control");
    }

    static BT::PortsList providedPorts() {

        return { 
            BT::InputPort<double>("x"),
            BT::InputPort<double>("y"), 
            BT::InputPort<double>("yaw") //ない場合は自動で0.0に補正
        };
    }

    BT::NodeStatus onStart() override {
        double ref_x, ref_y, ref_yaw;
        if (!getInput("x", ref_x) || !getInput("y", ref_y) || !getInput("yaw", ref_yaw)){
            throw BT::RuntimeError("missing required input !");
        }

        if (!action_client_->action_server_is_ready()) {
            return BT::NodeStatus::FAILURE;
        }
        state_ = State::WAITING_GOAL_RESPONSE;
        goal_handle_.reset();

        PIDAction::Goal goal;
        goal.ref_x = ref_x;
        goal.ref_y = ref_y;
        goal.ref_yaw = ref_yaw;

        rclcpp_action::Client<PIDAction>::SendGoalOptions options;

        options.goal_response_callback =
            [this](GoalHandlePID::SharedPtr handle) {
                goal_handle_ = handle;
                state_ = handle ? State::RUNNING : State::FAILED;
            };

        options.feedback_callback =
            [this](
                GoalHandlePID::SharedPtr,
                const std::shared_ptr<const PIDAction::Feedback> feedback)
            {
                last_x_ = feedback->now_x;
                last_y_ = feedback->now_y;
                last_yaw_ = feedback->now_yaw;
            };

        options.result_callback =
            [this](const GoalHandlePID::WrappedResult & result) {
                state_ =
                    result.code == rclcpp_action::ResultCode::SUCCEEDED
                    ? State::SUCCEEDED
                    : State::FAILED;
            };

        action_client_->async_send_goal(goal, options);
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        if (state_ == State::SUCCEEDED) {
            return BT::NodeStatus::SUCCESS;
        }

        if (state_ == State::FAILED) {
            return BT::NodeStatus::FAILURE;
        }

        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override {
        if (goal_handle_) {
            action_client_->async_cancel_goal(goal_handle_);
        }

        state_ = State::IDLE;
    }

private:
    enum class State
    {
        IDLE,
        WAITING_GOAL_RESPONSE,
        RUNNING,
        SUCCEEDED,
        FAILED
    };

    rclcpp_action::Client<PIDAction>::SharedPtr action_client_;
    GoalHandlePID::SharedPtr goal_handle_;
    State state_{State::IDLE};

    double last_x_{0.0};
    double last_y_{0.0};
    double last_yaw_{0.0};
};


// ==========================================
// メイン処理: BTの構築と実行
// ==========================================
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("bt_executor_node");

    BT::BehaviorTreeFactory factory;

    // 1. ノードの登録

    factory.registerBuilder<NavIdNode>(
        "NavId",
        [node](const std::string& name,
            const BT::NodeConfiguration& config)
        {
            return std::make_unique<NavIdNode>(
                name,
                config,
                node);
        });



    factory.registerBuilder<EsePIDNode>(
        "EsePID",
        [node](const std::string& name,
            const BT::NodeConfiguration& config)
        {
            return std::make_unique<EsePIDNode>(
                name,
                config,
                node);
        });

    factory.registerBuilder<MoveRotatePIDNode>(
        "MoveRotatePID",
        [node](const std::string& name,
            const BT::NodeConfiguration& config)
        {
            return std::make_unique<MoveRotatePIDNode>(
                name,
                config,
                node);
        });

        // 2. XMLファイルからツリーを生成
    // パッケージのインストール先(share)からXMLの絶対パスを動的に取得する
    std::string package_share_directory = ament_index_cpp::get_package_share_directory("simple_robot_description");
    std::string xml_path = package_share_directory + "/config/w6_simple_NavID.xml";
    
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