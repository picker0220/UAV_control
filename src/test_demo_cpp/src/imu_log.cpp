#include <cstdio>
#include <fstream> // 1. 引入文件流头文件
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

class ImuPrintNode : public rclcpp::Node
{
public:
    ImuPrintNode() : Node("imu_print_node")
    {
        // --- 核心改动 1: 打开文件 ---
        // 建议写绝对路径，否则文件可能会被保存在 ~/.ros/ 目录下找不着
        // 请把下面的 "your_username" 改成你的用户名！
        std::string file_path = "/home/orinnx/fastlio_ws/src/test_demo_cpp/log/12_xyz-100.txt";
        
        // std::ios::out 表示写模式
        // std::ios::app 表示追加模式(append)，如果你希望每次运行都覆盖旧文件，就去掉这个 app
        out_file_.open(file_path, std::ios::out);

        if (!out_file_.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "无法打开文件: %s", file_path.c_str());
        } else {
            RCLCPP_INFO(this->get_logger(), "数据将写入: %s", file_path.c_str());
            // // (可选) 写个表头
            // out_file_ << "timestamp,acc_x,acc_y,acc_z" << std::endl;
        }

        subscription_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/livox/imu", 10, std::bind(&ImuPrintNode::topic_callback, this, std::placeholders::_1));
    }

    // --- 核心改动 2: 析构函数中关闭文件 ---
    ~ImuPrintNode()
    {
        if (out_file_.is_open()) {
            out_file_.close();
            RCLCPP_INFO(this->get_logger(), "文件已保存并关闭。");
        }
    }

private:
    void topic_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        // 1. 获取当前时间 (秒.纳秒)
        double timestamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;

        // 2. 终端打印 (看着爽)
        printf("Saving -> Timestamp: %.3f | Acc: [%.2f, %.2f, %.2f]\r", 
               timestamp,
               msg->linear_acceleration.x,
               msg->linear_acceleration.y,
               msg->linear_acceleration.z);
        fflush(stdout);

        // --- 核心改动 3: 写入文件 ---
        if (out_file_.is_open()) {
            // 写入格式: 时间戳 x y z
            out_file_ << msg->linear_acceleration.x << " "
                      << msg->linear_acceleration.y << " "
                      << msg->linear_acceleration.z << std::endl;
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
    std::ofstream out_file_; // 定义文件流对象
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ImuPrintNode>());
    rclcpp::shutdown();
    return 0;
}