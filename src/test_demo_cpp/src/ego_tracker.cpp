#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "mavros_msgs/srv/command_bool.hpp"
#include "mavros_msgs/srv/set_mode.hpp"
#include "quadrotor_msgs/msg/position_command.hpp"

using namespace std::chrono_literals;

class EgoTrackerNode : public rclcpp::Node
{
public:
    EgoTrackerNode()
    : Node("ego_tracker_node"),
      has_planner_cmd_(false),
      last_yaw_(0.0),
      setpoint_count_(0),
      offboard_control_enabled_(true),
      offboard_has_been_entered_(false)
    {
        // 订阅 MAVROS 状态
        state_sub_ = this->create_subscription<mavros_msgs::msg::State>(
            "mavros/state",
            10,
            std::bind(&EgoTrackerNode::stateCallback, this, std::placeholders::_1)
        );

        // 订阅 Ego-Planner 的位置指令
        planner_sub_ = this->create_subscription<quadrotor_msgs::msg::PositionCommand>(
            "/planning/pos_cmd",
            50,
            std::bind(&EgoTrackerNode::plannerCmdCallback, this, std::placeholders::_1)
        );

        // 发布 MAVROS 位置 setpoint
        local_pos_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "mavros/setpoint_position/local",
            50
        );

        // 服务客户端
        arming_client_ = this->create_client<mavros_msgs::srv::CommandBool>(
            "mavros/cmd/arming"
        );

        set_mode_client_ = this->create_client<mavros_msgs::srv::SetMode>(
            "mavros/set_mode"
        );

        // 初始化默认起飞悬停点：0.5m
        target_pose_.header.frame_id = "map";
        target_pose_.pose.position.x = 0.0;
        target_pose_.pose.position.y = 0.0;
        target_pose_.pose.position.z = 0.5;
        target_pose_.pose.orientation.x = 0.0;
        target_pose_.pose.orientation.y = 0.0;
        target_pose_.pose.orientation.z = 0.0;
        target_pose_.pose.orientation.w = 1.0;

        last_request_time_ = this->now();

        // 50Hz 主循环
        timer_ = this->create_wall_timer(
            20ms,
            std::bind(&EgoTrackerNode::timerCallback, this)
        );

        RCLCPP_INFO(this->get_logger(),
                    "EgoTrackerNode started. Initial hover height = 0.5m");
    }

private:
    void stateCallback(const mavros_msgs::msg::State::SharedPtr msg)
    {
        current_state_ = *msg;
    }

    void plannerCmdCallback(const quadrotor_msgs::msg::PositionCommand::SharedPtr msg)
    {
        // 如果已经让权给飞手/其他模式，就不再更新目标
        if (!offboard_control_enabled_) {
            return;
        }

        target_pose_.header.stamp = this->now();
        target_pose_.header.frame_id = "map";

        // 提取位置
        target_pose_.pose.position.x = msg->position.x;
        target_pose_.pose.position.y = msg->position.y;
        target_pose_.pose.position.z = msg->position.z;

        // 根据速度方向动态计算 yaw
        const double vx = msg->velocity.x;
        const double vy = msg->velocity.y;
        const double speed_2d = std::sqrt(vx * vx + vy * vy);

        double target_yaw = last_yaw_;
        if (speed_2d > 0.1) {
            target_yaw = std::atan2(vy, vx);
            last_yaw_ = target_yaw;
        }

        // yaw -> quaternion
        target_pose_.pose.orientation.w = std::cos(target_yaw / 2.0);
        target_pose_.pose.orientation.x = 0.0;
        target_pose_.pose.orientation.y = 0.0;
        target_pose_.pose.orientation.z = std::sin(target_yaw / 2.0);

        has_planner_cmd_ = true;
    }

    void timerCallback()
    {
        target_pose_.header.stamp = this->now();

        // 1. 等待 FCU 连接
        if (!current_state_.connected) {
            RCLCPP_INFO_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                2000,
                "Waiting for FCU connection..."
            );
            return;
        }

        // 2. 等待服务可用
        if (!set_mode_client_->wait_for_service(0s) ||
            !arming_client_->wait_for_service(0s)) {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                2000,
                "Waiting for mavros services..."
            );
            return;
        }

        // 3. 如果已经进入过 OFFBOARD，之后又发现模式不再是 OFFBOARD，
        //    说明飞手/上层系统已经切走了，这时必须彻底让权，不能再抢回来
        if (offboard_has_been_entered_ && current_state_.mode != "OFFBOARD") {
            if (offboard_control_enabled_) {
                offboard_control_enabled_ = false;
                RCLCPP_WARN(
                    this->get_logger(),
                    "Detected mode takeover: current mode = %s. Stop publishing setpoints and stop requesting OFFBOARD.",
                    current_state_.mode.c_str()
                );
            }

            RCLCPP_INFO_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                3000,
                "External tracking disabled. Current mode: %s",
                current_state_.mode.c_str()
            );
            return;
        }

        // 4. 一旦让权，就什么都不再做
        if (!offboard_control_enabled_) {
            return;
        }

        // 5. 切 OFFBOARD 前先预发送 100 个 setpoint
        if (setpoint_count_ < 100) {
            local_pos_pub_->publish(target_pose_);
            ++setpoint_count_;

            if (setpoint_count_ == 100) {
                RCLCPP_INFO(this->get_logger(),
                            "Initial setpoints sent, ready to enter OFFBOARD.");
            }
            return;
        }

        // 6. 正常运行时持续发布目标位置
        //    没有 planner 指令时，target_pose_ 仍然是默认的 (0,0,0.5)
        local_pos_pub_->publish(target_pose_);

        auto now = this->now();

        // 7. 尝试切 OFFBOARD
        if (current_state_.mode != "OFFBOARD" &&
            (now - last_request_time_) > rclcpp::Duration::from_seconds(5.0))
        {
            auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
            request->base_mode = 0;
            request->custom_mode = "OFFBOARD";

            set_mode_client_->async_send_request(
                request,
                [this](rclcpp::Client<mavros_msgs::srv::SetMode>::SharedFuture future) {
                    try {
                        auto response = future.get();
                        if (response->mode_sent) {
                            RCLCPP_INFO(this->get_logger(), "Offboard enabled");
                        } else {
                            RCLCPP_WARN(this->get_logger(), "Failed to send OFFBOARD command");
                        }
                    } catch (const std::exception &e) {
                        RCLCPP_ERROR(this->get_logger(),
                                     "SetMode service call failed: %s", e.what());
                    }
                }
            );

            last_request_time_ = now;
            return;
        }

        // 8. 标记：已经进入过 OFFBOARD
        if (current_state_.mode == "OFFBOARD") {
            offboard_has_been_entered_ = true;
        }

        // 9. 尝试解锁
        if (!current_state_.armed &&
            (now - last_request_time_) > rclcpp::Duration::from_seconds(5.0))
        {
            auto request = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
            request->value = true;

            arming_client_->async_send_request(
                request,
                [this](rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedFuture future) {
                    try {
                        auto response = future.get();
                        if (response->success) {
                            RCLCPP_INFO(this->get_logger(), "Vehicle armed");
                        } else {
                            RCLCPP_WARN(this->get_logger(), "Arming failed");
                        }
                    } catch (const std::exception &e) {
                        RCLCPP_ERROR(this->get_logger(),
                                     "Arming service call failed: %s", e.what());
                    }
                }
            );

            last_request_time_ = now;
            return;
        }

        // 10. 状态提示
        if (!has_planner_cmd_) {
            RCLCPP_INFO_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                3000,
                "No planner command received yet. Hovering at initial point (0, 0, 0.5)."
            );
        } else if (current_state_.mode == "OFFBOARD" && current_state_.armed) {
            RCLCPP_INFO_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                3000,
                "Tracking Ego-Planner target in OFFBOARD mode."
            );
        }
    }

private:
    mavros_msgs::msg::State current_state_;
    geometry_msgs::msg::PoseStamped target_pose_;

    bool has_planner_cmd_;
    double last_yaw_;
    int setpoint_count_;

    bool offboard_control_enabled_;
    bool offboard_has_been_entered_;

    rclcpp::Time last_request_time_;

    rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
    rclcpp::Subscription<quadrotor_msgs::msg::PositionCommand>::SharedPtr planner_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr local_pos_pub_;

    rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arming_client_;
    rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr set_mode_client_;

    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<EgoTrackerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}