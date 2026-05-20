#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <fstream>
#include <string>
#include <iomanip>
#include <chrono>

class ImuRecorderNode : public rclcpp::Node {
public:
    ImuRecorderNode() : Node("imu_recorder_node") {
        // 1. 定义保存路径
        std::string log_dir = "/home/orinnx/fastlio_ws/src/test_demo_cpp/log/";
        
        // 2. 打开三个 txt 文件
        px4_file_.open(log_dir + "px4_imu.txt");
        oak_file_.open(log_dir + "oak_imu.txt");
        lidar_file_.open(log_dir + "lidar_imu.txt");

        // 检查文件是否成功打开 (必须确保 log 文件夹已提前在终端中用 mkdir 创建好)
        if (!px4_file_.is_open() || !oak_file_.is_open() || !lidar_file_.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open log files. Please check if the directory exists: %s", log_dir.c_str());
            return;
        }

        // 写入表头 (可选，方便后续 MATLAB/Python 读取)
        std::string header = "timestamp ax ay az gx gy gz\n";
        px4_file_ << header;
        oak_file_ << header;
        lidar_file_ << header;

        RCLCPP_INFO(this->get_logger(), "Log files opened successfully. Start recording...");

        // 3. 使用 Lambda 表达式创建订阅者，并指定 QoS 为 SensorDataQoS
        auto px4_cb = [this](const sensor_msgs::msg::Imu::SharedPtr msg) { this->process_imu_data(msg, px4_file_); };
        auto oak_cb = [this](const sensor_msgs::msg::Imu::SharedPtr msg) { this->process_imu_data(msg, oak_file_); };
        auto lidar_cb = [this](const sensor_msgs::msg::Imu::SharedPtr msg) { this->process_imu_data(msg, lidar_file_); };

        // 关键修改：将队列长度 200 替换为 rclcpp::SensorDataQoS()
        // 强烈建议把 OAK 和 LiDAR 的订阅也加上 SensorDataQoS，这是接收传感器数据的标准做法
        px4_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/mavros/imu/data_raw", rclcpp::SensorDataQoS(), px4_cb);
            
        oak_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/imu", rclcpp::SensorDataQoS(), oak_cb);
            
        lidar_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/livox/imu", rclcpp::SensorDataQoS(), lidar_cb);
    }

    ~ImuRecorderNode() {
        // 节点销毁时安全关闭文件
        if (px4_file_.is_open()) px4_file_.close();
        if (oak_file_.is_open()) oak_file_.close();
        if (lidar_file_.is_open()) lidar_file_.close();
        RCLCPP_INFO(this->get_logger(), "Log files closed safely.");
    }

private:
    // 核心处理函数：所有订阅者复用这段逻辑
    void process_imu_data(const sensor_msgs::msg::Imu::SharedPtr msg, std::ofstream& file) {
        if (file.is_open()) {
            // 将 ROS 2 时间戳转换为浮点数秒
            double timestamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
            
            // 写入数据：时间戳, 加速度(x,y,z), 角速度(x,y,z)
            file << std::fixed << std::setprecision(6) 
                 << timestamp << " "
                 << msg->linear_acceleration.x << " " 
                 << msg->linear_acceleration.y << " " 
                 << msg->linear_acceleration.z << " "
                 << msg->angular_velocity.x << " " 
                 << msg->angular_velocity.y << " " 
                 << msg->angular_velocity.z << "\n";
        }
    }

    // 订阅者指针
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr px4_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr oak_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr lidar_sub_;

    // 文件流对象
    std::ofstream px4_file_;
    std::ofstream oak_file_;
    std::ofstream lidar_file_;
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ImuRecorderNode>());
    rclcpp::shutdown();
    return 0;
}