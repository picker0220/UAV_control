#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"

class OdomFilterNode : public rclcpp::Node
{
public:
    OdomFilterNode() : Node("odom_filter_node")
    {
        // 1. 创建订阅者：订阅 /Odometry
        subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/Odometry", 10, std::bind(&OdomFilterNode::topic_callback, this, std::placeholders::_1));

        // 2. 创建发布者：发布到 /Odometry_test
        publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("/Odometry_test", 10);

        RCLCPP_INFO(this->get_logger(), "Odom Filter Node has been started.");
    }

private:
    void topic_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        // 创建一个新的 Odom 消息
        auto new_msg = nav_msgs::msg::Odometry();

        // --- 核心逻辑：只保留位置 XYZ ---
        
        // 1. 复制 Header (保留时间戳和坐标系 frame_id，这很重要)
        new_msg.header = msg->header;
        new_msg.child_frame_id = msg->child_frame_id;

        // 2. 提取位置 (Position)
        new_msg.pose.pose.position.x = msg->pose.pose.position.x;
        new_msg.pose.pose.position.y = msg->pose.pose.position.y;
        new_msg.pose.pose.position.z = msg->pose.pose.position.z;

        // 3. 处理姿态 (Orientation)
        // 注意：不能全为0，全为0是非法四元数，RViz会报错。
        // 我们设为单位四元数 (w=1, x=0, y=0, z=0)，代表“没有旋转”
        // new_msg.pose.pose.orientation.w = 1.0;
        // new_msg.pose.pose.orientation.x = 0.0;
        // new_msg.pose.pose.orientation.y = 0.0;
        // new_msg.pose.pose.orientation.z = 0.0;

        // 4. 发布消息
        // publisher_->publish(new_msg);
        
        // (可选) 打印一下，确认在运行
        printf("[%.2f, %.2f, %.2f]\n", 
       new_msg.pose.pose.position.x, 
       new_msg.pose.pose.position.y, 
       new_msg.pose.pose.position.z);
    }

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OdomFilterNode>());
    rclcpp::shutdown();
    return 0;
}