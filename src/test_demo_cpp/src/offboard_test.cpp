#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "mavros_msgs/srv/command_bool.hpp"
#include "mavros_msgs/srv/set_mode.hpp"

using namespace std::chrono_literals;

class OffboardTakeoffHoverNode : public rclcpp::Node
{
public:
    OffboardTakeoffHoverNode()
    : Node("offboard_takeoff_hover_node"),
      setpoint_count_(0),
      offboard_control_enabled_(true),
      offboard_has_been_entered_(false)
    {
        state_sub_ = this->create_subscription<mavros_msgs::msg::State>(
            "mavros/state",
            10,
            std::bind(&OffboardTakeoffHoverNode::stateCallback, this, std::placeholders::_1)
        );

        local_pos_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "mavros/setpoint_position/local",
            10
        );

        arming_client_ = this->create_client<mavros_msgs::srv::CommandBool>(
            "mavros/cmd/arming"
        );

        set_mode_client_ = this->create_client<mavros_msgs::srv::SetMode>(
            "mavros/set_mode"
        );

        target_pose_.header.frame_id = "map";
        target_pose_.pose.position.x = 0.0;
        target_pose_.pose.position.y = 0.0;
        target_pose_.pose.position.z = 0.5;
        target_pose_.pose.orientation.x = 0.0;
        target_pose_.pose.orientation.y = 0.0;
        target_pose_.pose.orientation.z = 0.0;
        target_pose_.pose.orientation.w = 1.0;

        last_request_time_ = this->now();

        timer_ = this->create_wall_timer(
            50ms,
            std::bind(&OffboardTakeoffHoverNode::timerCallback, this)
        );

        RCLCPP_INFO(this->get_logger(), "OffboardTakeoffHoverNode started.");
    }

private:
    void stateCallback(const mavros_msgs::msg::State::SharedPtr msg)
    {
        current_state_ = *msg;
    }

    void timerCallback()
    {
        target_pose_.header.stamp = this->now();

        if (!current_state_.connected) {
            RCLCPP_INFO_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                2000,
                "Waiting for FCU connection..."
            );
            return;
        }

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

        // 如果已经进入过 OFFBOARD，而现在模式不再是 OFFBOARD，
        // 说明飞手/飞控已经切走了，这时彻底停止外部控制，不再抢回。
        if (offboard_has_been_entered_ && current_state_.mode != "OFFBOARD") {
            if (offboard_control_enabled_) {
                offboard_control_enabled_ = false;
                RCLCPP_WARN(
                    this->get_logger(),
                    "Detected manual/mode takeover: current mode = %s. Stop publishing setpoints and stop requesting OFFBOARD.",
                    current_state_.mode.c_str()
                );
            }

            RCLCPP_INFO_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                3000,
                "External OFFBOARD control disabled. Current mode: %s",
                current_state_.mode.c_str()
            );
            return;
        }

        // 如果已经让权，就什么都不做
        if (!offboard_control_enabled_) {
            return;
        }

        // 预发送 setpoint，PX4 进入 OFFBOARD 前需要持续 setpoint 流
        if (setpoint_count_ < 100) {
            local_pos_pub_->publish(target_pose_);
            ++setpoint_count_;

            if (setpoint_count_ == 100) {
                RCLCPP_INFO(this->get_logger(), "Initial setpoints sent, ready for OFFBOARD.");
            }
            return;
        }

        // 正常 OFFBOARD 运行期间持续发布 setpoint
        local_pos_pub_->publish(target_pose_);

        auto now = this->now();

        // 先切 OFFBOARD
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
                            RCLCPP_INFO(this->get_logger(), "OFFBOARD enabled");
                        } else {
                            RCLCPP_WARN(this->get_logger(), "Failed to send OFFBOARD command");
                        }
                    } catch (const std::exception &e) {
                        RCLCPP_ERROR(this->get_logger(), "SetMode OFFBOARD failed: %s", e.what());
                    }
                }
            );

            last_request_time_ = now;
            return;
        }

        // 记录已经进入过 OFFBOARD
        if (current_state_.mode == "OFFBOARD") {
            offboard_has_been_entered_ = true;
        }

        // 再解锁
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
                        RCLCPP_ERROR(this->get_logger(), "Arming failed: %s", e.what());
                    }
                }
            );

            last_request_time_ = now;
            return;
        }

        if (current_state_.mode == "OFFBOARD" && current_state_.armed) {
            RCLCPP_INFO_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                3000,
                "Vehicle is hovering at (0.0, 0.0, 0.5) in OFFBOARD mode."
            );
        }
    }

private:
    mavros_msgs::msg::State current_state_;

    rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr local_pos_pub_;
    rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arming_client_;
    rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr set_mode_client_;
    rclcpp::TimerBase::SharedPtr timer_;

    geometry_msgs::msg::PoseStamped target_pose_;
    rclcpp::Time last_request_time_;

    int setpoint_count_;
    bool offboard_control_enabled_;
    bool offboard_has_been_entered_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<OffboardTakeoffHoverNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}