#include <cstdio>
#include <vector>
#include <cmath>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"

class CalibTransformerNode : public rclcpp::Node
{
public:
    CalibTransformerNode() : Node("calib_transformer_node")
    {
        // --------------------------------------------------------------------
        // 1. 初始化标定参数 (硬编码你提供的矩阵和偏置)
        // --------------------------------------------------------------------
        
        // 旋转矩阵 R (3x3)
        // 注意：Eigen 初始化是按行优先还是列优先，这里使用 << 逐个赋值最稳妥
        R_z_ << -1.0, 0.0, 0.0,
                0.0, -1.0,  0.0,
                0.0, 0.0,  1.0;
        R_calib_ << 0.904137, -0.009658, -0.428225,
                    0.001336,  1.001188,  0.004782,
                0.424351, -0.003348,  0.903545;
        //  R_calib_ << -0.904137, 0.009658, 0.428225,
        //             -0.001336,  -1.001188,  -0.004782,
        //         0.424351, -0.003348,  0.903545;
        // 偏置向量 T (3x1)
        T_calib_ << 0.001082,
                    0.001502,
                   -0.007954;
        // T_calib_ << -0.001082,
        //             -0.001502,
        //            -0.007954;            
        R_calib_ = R_z_ * R_calib_;
        T_calib_ = R_z_ * T_calib_;
        // 从旋转矩阵提取四元数，用于旋转姿态 (Orientation)
        // 注意：由于你的矩阵数值可能有微小误差或包含微小尺度(1.001)，
        // 我们需要对其进行归一化以确保它是一个合法的旋转四元数
        q_calib_ = Eigen::Quaterniond(R_calib_).normalized();

        // --------------------------------------------------------------------
        // 2. 创建订阅者和发布者
        // --------------------------------------------------------------------

        // 处理 /Odometry
        sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/Odometry", 10, std::bind(&CalibTransformerNode::odom_callback, this, std::placeholders::_1));
        pub_odom_ = this->create_publisher<nav_msgs::msg::Odometry>("/Odometry_calibrated", 10);

        // 处理 /path
        sub_path_ = this->create_subscription<nav_msgs::msg::Path>(
            "/path", 10, std::bind(&CalibTransformerNode::path_callback, this, std::placeholders::_1));
        pub_path_ = this->create_publisher<nav_msgs::msg::Path>("/path_calibrated", 10);

        RCLCPP_INFO(this->get_logger(), "Calib Transformer Started. Waiting for /Odometry and /path...");
        RCLCPP_INFO(this->get_logger(), "Output topics: /Odometry_calibrated, /path_calibrated");
    }

private:
    // --- 里程计回调函数 ---
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        nav_msgs::msg::Odometry new_msg = *msg; // 复制一份原始消息

        // 1. 提取原始位置和姿态
        Eigen::Vector3d pos_raw(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
        Eigen::Quaterniond q_raw(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x, 
                                 msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);

        // 2. 应用变换
        // 位置变换: P_new = R * P_old + T
        Eigen::Vector3d pos_new = R_calib_ * pos_raw + T_calib_;
        
        // 姿态变换: Q_new = Q_calib * Q_old
        // (左乘表示在固定坐标系下的旋转，右乘表示在自身坐标系下的旋转，通常校准是左乘)
        Eigen::Quaterniond q_new = q_calib_ * q_raw;

        // 3. 填回消息
        new_msg.pose.pose.position.x = pos_new.x();
        new_msg.pose.pose.position.y = pos_new.y();
        new_msg.pose.pose.position.z = pos_new.z();

        new_msg.pose.pose.orientation.x = q_new.x();
        new_msg.pose.pose.orientation.y = q_new.y();
        new_msg.pose.pose.orientation.z = q_new.z();
        new_msg.pose.pose.orientation.w = q_new.w();

        // (可选) 这里的 Twist (速度) 理论上也要旋转，但为了可视化轨迹对比，只改Pose足够了
        // 提取原始线速度 (Linear Velocity)
        Eigen::Vector3d vel_linear_raw(msg->twist.twist.linear.x, 
                                       msg->twist.twist.linear.y, 
                                       msg->twist.twist.linear.z);
        // 提取原始角速度 (Angular Velocity)
        Eigen::Vector3d vel_angular_raw(msg->twist.twist.angular.x, 
                                        msg->twist.twist.angular.y, 
                                        msg->twist.twist.angular.z);

        // 速度变换: V_new = R * V_old (注意：速度不需要加平移 T)
        Eigen::Vector3d vel_linear_new = R_calib_ * vel_linear_raw;
        Eigen::Vector3d vel_angular_new = R_calib_ * vel_angular_raw;

        // 填回消息
        new_msg.twist.twist.linear.x = vel_linear_new.x();
        new_msg.twist.twist.linear.y = vel_linear_new.y();
        new_msg.twist.twist.linear.z = vel_linear_new.z();

        new_msg.twist.twist.angular.x = vel_angular_new.x();
        new_msg.twist.twist.angular.y = vel_angular_new.y();
        new_msg.twist.twist.angular.z = vel_angular_new.z();

        pub_odom_->publish(new_msg);
    }

    // --- 路径回调函数 ---
    void path_callback(const nav_msgs::msg::Path::SharedPtr msg)
    {
        nav_msgs::msg::Path new_msg = *msg; // 复制 header 等信息

        // 遍历路径中的每一个点进行变换
        for (size_t i = 0; i < new_msg.poses.size(); ++i) {
            // 提取
            Eigen::Vector3d pos_raw(msg->poses[i].pose.position.x, 
                                    msg->poses[i].pose.position.y, 
                                    msg->poses[i].pose.position.z);
            Eigen::Quaterniond q_raw(msg->poses[i].pose.orientation.w, 
                                     msg->poses[i].pose.orientation.x, 
                                     msg->poses[i].pose.orientation.y, 
                                     msg->poses[i].pose.orientation.z);

            // 变换
            Eigen::Vector3d pos_new = R_calib_ * pos_raw + T_calib_;
            Eigen::Quaterniond q_new = q_calib_ * q_raw;

            // 赋值回新消息
            new_msg.poses[i].pose.position.x = pos_new.x();
            new_msg.poses[i].pose.position.y = pos_new.y();
            new_msg.poses[i].pose.position.z = pos_new.z();

            new_msg.poses[i].pose.orientation.x = q_new.x();
            new_msg.poses[i].pose.orientation.y = q_new.y();
            new_msg.poses[i].pose.orientation.z = q_new.z();
            new_msg.poses[i].pose.orientation.w = q_new.w();
        }

        pub_path_->publish(new_msg);
    }

    // 成员变量
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;

    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub_path_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;

    Eigen::Matrix3d R_calib_;    
    Eigen::Matrix3d R_z_;
    Eigen::Vector3d T_calib_;
    Eigen::Quaterniond q_calib_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CalibTransformerNode>());
    rclcpp::shutdown();
    return 0;
}