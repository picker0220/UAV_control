#include <cstdio> // 用于 printf
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp" // 必须包含 IMU 消息头文件

class ImuPrintNode : public rclcpp::Node
{
public:
    ImuPrintNode() : Node("imu_print_node")
    {
        // 创建订阅者
        // 话题名: "/livox/imu"
        // 队列长度: 10
        subscription_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/mavros/imu/data_raw", 10, std::bind(&ImuPrintNode::topic_callback, this, std::placeholders::_1));
            
        RCLCPP_INFO(this->get_logger(), "IMU Listener has started. Waiting for /livox/imu...");
    }

private:
    void topic_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        // 直接打印 linear_acceleration 的 x, y, z
        // 使用 \r (回车符) 而不是 \n (换行符)，可以让数据在同一行刷新，看起来更直观
        printf("Linear Acc: [X: %.2f, Y: %.2f, Z: %.2f]\n", 
               msg->linear_acceleration.x,
               msg->linear_acceleration.y,
               msg->linear_acceleration.z);
               
        // 强制刷新缓冲区，确保内容立即显示
        // fflush(stdout); 
    }

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ImuPrintNode>());
    rclcpp::shutdown();
    return 0;
}