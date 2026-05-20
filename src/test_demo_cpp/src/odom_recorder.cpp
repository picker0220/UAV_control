#include <cstdio>
#include <fstream> // 文件流
#include <iomanip> // 格式控制
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"

class OdomRecorderNode : public rclcpp::Node
{
public:
    OdomRecorderNode() : Node("odom_recorder_node")
    {
        // ---------------------------------------------------------
        // 1. 设置保存路径 (请务必修改为你的真实用户名)
        // ---------------------------------------------------------
        file_path_ = "/home/orinnx/fastlio_ws/src/test_demo_cpp/log/odom_data.txt";

        // 2. 打开文件
        // std::ios::out : 写模式
        // std::ios::app : 追加模式 (Append)。每来一个新点，就往文件末尾加一行，不会覆盖旧数据。
        out_file_.open(file_path_, std::ios::out | std::ios::app);

        if (!out_file_.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "无法打开文件: %s", file_path_.c_str());
        } else {
            RCLCPP_INFO(this->get_logger(), "开始记录里程计数据到: %s", file_path_.c_str());
            // (可选) 如果文件是空的，写入一行表头
            // out_file_.tellp() == 0 检查文件指针是否在开头
            if (out_file_.tellp() == 0) {
                out_file_ << "# timestamp x y z q_x q_y q_z q_w" << std::endl;
            }
        }

        // 3. 订阅 /Odometry
        subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/Odometry", 10, std::bind(&OdomRecorderNode::topic_callback, this, std::placeholders::_1));
    }

    // 析构函数：确保节点关闭时保存文件
    ~OdomRecorderNode()
    {
        if (out_file_.is_open()) {
            out_file_.close();
            RCLCPP_INFO(this->get_logger(), "文件已保存并关闭。");
        }
    }

private:
    void topic_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        // 提取时间戳
        double timestamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;

        // 提取位置 (Position)
        double tx = msg->pose.pose.position.x;
        double ty = msg->pose.pose.position.y;
        double tz = msg->pose.pose.position.z;

        // 提取四元数 (Quaternion)
        double qx = msg->pose.pose.orientation.x;
        double qy = msg->pose.pose.orientation.y;
        double qz = msg->pose.pose.orientation.z;
        double qw = msg->pose.pose.orientation.w;

        // --- 功能 A: 终端打印 (方便调试) ---
        // 使用 \r 原地刷新，只显示小数点后2位，看着清爽
        printf("Odom: Pos[%.2f, %.2f, %.2f] Ori[%.2f, %.2f, %.2f, %.2f]\r", 
               tx, ty, tz, qx, qy, qz, qw);
        fflush(stdout);

        // --- 功能 B: 写入文件 (保存数据) ---
        if (out_file_.is_open()) {
            // 使用 fixed 和 setprecision(6) 保证高精度记录
            out_file_ << std::fixed << std::setprecision(6)
                      << timestamp << " "
                      << tx << " " << ty << " " << tz << " "
                      << qx << " " << qy << " " << qz << " " << qw << std::endl;
        }
    }

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
    std::ofstream out_file_;
    std::string file_path_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OdomRecorderNode>());
    rclcpp::shutdown();
    return 0;
}