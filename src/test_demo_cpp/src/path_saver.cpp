#include <cstdio>
#include <fstream>
#include <iomanip>
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/path.hpp"

class PathSaverNode : public rclcpp::Node
{
public:
    PathSaverNode() : Node("path_saver_node")
    {
        // 1. 设置保存路径 (请修改为你的用户名)
        file_path_ = "/home/orinnx/fastlio_ws/src/test_demo_cpp/log/final_trajectory.txt";

        // 2. 订阅话题
        // 我们只需要最新的那一条完整的 Path 消息，所以队列长度设为 1 足够了
        subscription_ = this->create_subscription<nav_msgs::msg::Path>(
            "/path", 1, std::bind(&PathSaverNode::topic_callback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "节点已启动。正在后台记录路径...");
        RCLCPP_INFO(this->get_logger(), "提示：数据将在您按下 Ctrl+C 后自动保存到 %s", file_path_.c_str());
    }

    // --- 核心改动：析构函数 ---
    // 当你按 Ctrl+C 关闭节点时，这个函数会被自动调用
    ~PathSaverNode()
    {
        save_file();
    }

private:
    void topic_callback(const nav_msgs::msg::Path::SharedPtr msg)
    {
        // 运行时什么都不存硬盘，只把最新的消息指针保存到内存里
        // 这是一个极轻量级的操作
        latest_path_ = msg;
        
        // (可选) 可以在终端打印一下当前收到了多少个点，让你知道它还活着
        // printf("Received path update with %zu poses...\r", msg->poses.size());
        // fflush(stdout);
    }

    void save_file()
    {
        // 1. 检查有没有收到过数据
        if (!latest_path_) {
            RCLCPP_WARN(this->get_logger(), "未收到任何 Path 数据，跳过保存。");
            return;
        }

        RCLCPP_INFO(this->get_logger(), "正在保存最终轨迹文件...");

        std::ofstream out_file(file_path_, std::ios::out | std::ios::trunc);
        if (!out_file.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "错误：无法打开文件 %s", file_path_.c_str());
            return;
        }

        // 2. 写入表头 (TUM 格式标准)
        out_file << "# timestamp x y z q_x q_y q_z q_w" << std::endl;

        // 3. 遍历内存中缓存的那条最新 Path
        for (const auto& pose_stamped : latest_path_->poses) {
            double timestamp = pose_stamped.header.stamp.sec + pose_stamped.header.stamp.nanosec * 1e-9;
            
            out_file << std::fixed << std::setprecision(6) 
                     << timestamp << " "
                     << pose_stamped.pose.position.x << " "
                     << pose_stamped.pose.position.y << " "
                     << pose_stamped.pose.position.z << " "
                     << pose_stamped.pose.orientation.x << " "
                     << pose_stamped.pose.orientation.y << " "
                     << pose_stamped.pose.orientation.z << " "
                     << pose_stamped.pose.orientation.w << std::endl;
        }

        out_file.close();
        RCLCPP_INFO(this->get_logger(), "成功！轨迹已保存，共包含 %zu 个点。", latest_path_->poses.size());
    }

    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr subscription_;
    nav_msgs::msg::Path::SharedPtr latest_path_; // <--- 关键：用于缓存最新消息的成员变量
    std::string file_path_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PathSaverNode>());
    rclcpp::shutdown();
    return 0;
}