#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>

class FastLioToPX4 : public rclcpp::Node
{
public:
    FastLioToPX4() : Node("fastlio_to_px4_node")
    {
        // 1. 参数声明
        this->declare_parameter("fastlio_odom_topic", "/Odometry");
        this->declare_parameter("vision_pose_topic", "/mavros/vision_pose/pose");
        
        std::string fastlio_topic = this->get_parameter("fastlio_odom_topic").as_string();
        std::string vision_topic = this->get_parameter("vision_pose_topic").as_string();
        
        // 2. 初始化关键的变换矩阵 R_ext (即 R_mounting)
        // 这是把你从 "camera_init(斜)" 转换到 "world(正)" 的矩阵
        // 数值来自我们之前的计算
        R_ext_ << -0.904137,  0.009658,  0.428225,
                  -0.001336, -1.001188, -0.004782,
                   0.424351, -0.003348,  0.903545;


        // 3. 创建订阅与发布
        // 使用 Best Effort QoS 以匹配 Fast-LIO 的默认发布策略
        rclcpp::QoS qos_sub(10);
        qos_sub.reliability(rclcpp::ReliabilityPolicy::BestEffort);

        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            fastlio_topic, qos_sub,
            std::bind(&FastLioToPX4::odomCallback, this, std::placeholders::_1));
        
        vision_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            vision_topic, 10);
        
        RCLCPP_INFO(this->get_logger(), "C++ Bridge Started. Mode: Matrix Correction (Sandwich Transform)");
        RCLCPP_INFO(this->get_logger(), "Correction Matrix Loaded.");
    }

private:
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        // --- 步骤 1: 提取原始数据到 Eigen ---
        Eigen::Vector3d pos_raw(
            msg->pose.pose.position.x,
            msg->pose.pose.position.y,
            msg->pose.pose.position.z
        );

        Eigen::Quaterniond q_raw(
            msg->pose.pose.orientation.w,
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z
        );

        // --- 步骤 2: 执行核心数学变换 ---
        
        // A. 位置修正: P_new = R_ext * P_raw
        Eigen::Vector3d pos_fixed = R_ext_ * pos_raw;                
        // Eigen::Vector3d pos_fixed = pos_raw;     

        // B. 姿态修正 (三明治变换): R_new = R_ext * R_raw * R_ext^T
        // 先将四元数转为旋转矩阵
        Eigen::Matrix3d mat_raw = q_raw.toRotationMatrix();
        
        // 执行三明治乘法
        Eigen::Matrix3d mat_fixed = R_ext_ * mat_raw * R_ext_.transpose();        
        // Eigen::Matrix3d mat_fixed = mat_raw;        
        
        // 转回四元数
        Eigen::Quaterniond q_fixed(mat_fixed);
        q_fixed.normalize(); // 归一化是一个好习惯

        // --- 步骤 3: 填充 PoseStamped 消息 ---
        geometry_msgs::msg::PoseStamped vision_pose;
        
        // 关键点：重写时间戳为当前时间，防止飞控因延迟拒收
        vision_pose.header.stamp = this->now();
        vision_pose.header.frame_id = "world"; // 你的目标坐标系

        // 填入修正后的位置
        vision_pose.pose.position.x = pos_fixed.x();
        vision_pose.pose.position.y = pos_fixed.y();
        vision_pose.pose.position.z = pos_fixed.z();

        // 填入修正后的姿态
        vision_pose.pose.orientation.w = q_fixed.w();
        vision_pose.pose.orientation.x = q_fixed.x();
        vision_pose.pose.orientation.y = q_fixed.y();
        vision_pose.pose.orientation.z = q_fixed.z();

        // --- 步骤 4: 发布 ---
        // 简单的 NaN 检查
        if (!std::isnan(pos_fixed.x()) && !std::isnan(q_fixed.w())) {
            vision_pub_->publish(vision_pose);
        }
    }

    // 成员变量
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr vision_pub_;
    Eigen::Matrix3d R_ext_; // 存储校准矩阵
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FastLioToPX4>());
    rclcpp::shutdown();
    return 0;
}