#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/image.hpp>
// 移除 PCL 相关头文件，引入 Livox 自定义消息头文件
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <fstream>
#include <string>
#include <iomanip>
#include <filesystem>
#include <vector>

namespace fs = std::filesystem;

class CameraImuRecorderNode : public rclcpp::Node {
public:
    CameraImuRecorderNode(const std::string& dataset_name) 
        : Node("camera_imu_recorder_node"), image_count_(0), lidar_count_(0) {
        
        // 1. 动态拼接基础目录
        std::string base_dir = "/home/orinnx/fastlio_ws/src/test_demo_cpp/log/" + dataset_name + "/";
        
        image_dir_ = base_dir + "image/";
        std::string oak_imu_dir = base_dir + "image_IMU/";
        lidar_dir_ = base_dir + "LiDAR/";
        std::string lidar_imu_dir = base_dir + "LiDAR_IMU/";
        std::string px4_imu_dir = base_dir + "PX4_IMU/";

        // 2. 自动创建多级目录
        fs::create_directories(image_dir_);
        fs::create_directories(oak_imu_dir);
        fs::create_directories(lidar_dir_);
        fs::create_directories(lidar_imu_dir);
        fs::create_directories(px4_imu_dir);

        // 3. 打开所有 timestamp/imu 记录文件
        img_ts_file_.open(image_dir_ + "image_timestamp.txt");
        lidar_ts_file_.open(base_dir + "LiDAR_timestamp.txt"); 
        oak_imu_file_.open(oak_imu_dir + "imu_data.txt");
        lidar_imu_file_.open(lidar_imu_dir + "imu_data.txt");
        px4_imu_file_.open(px4_imu_dir + "imu_data.txt");

        if (!img_ts_file_.is_open() || !lidar_ts_file_.is_open() || !px4_imu_file_.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "无法打开日志文件，请检查目录权限！路径: %s", base_dir.c_str());
            return;
        }

        // 写入表头
        img_ts_file_ << "# timestamp filename\n";
        lidar_ts_file_ << "# timestamp filename\n";
        std::string imu_header = "# timestamp ax ay az gx gy gz\n";
        oak_imu_file_ << imu_header;
        lidar_imu_file_ << imu_header;
        px4_imu_file_ << imu_header;

        // 4. 配置 QoS
        rclcpp::QoS qos = rclcpp::SensorDataQoS();

        // 5. 图像订阅：话题已更改为 /oak/rgb/image_raw
        img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/oak/rgb/image_raw", qos, std::bind(&CameraImuRecorderNode::image_callback, this, std::placeholders::_1));

        // 6. LiDAR 订阅：话题改为 /livox/lidar，类型改为 CustomMsg
        lidar_sub_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
            "/livox/lidar", qos, std::bind(&CameraImuRecorderNode::lidar_callback, this, std::placeholders::_1));

        // 7. IMU 订阅 (复用 Lambda)
        auto imu_process_func = [this](const sensor_msgs::msg::Imu::SharedPtr msg, std::ofstream& file) {
            if (file.is_open()) {
                double timestamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
                file << std::fixed << std::setprecision(6) << timestamp << " "
                     << msg->linear_acceleration.x << " " << msg->linear_acceleration.y << " " << msg->linear_acceleration.z << " "
                     << msg->angular_velocity.x << " " << msg->angular_velocity.y << " " << msg->angular_velocity.z << "\n";
            }
        };

        oak_imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/oak/imu/data", qos, [this, imu_process_func](const sensor_msgs::msg::Imu::SharedPtr msg) { imu_process_func(msg, oak_imu_file_); });

        lidar_imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/livox/imu", qos, [this, imu_process_func](const sensor_msgs::msg::Imu::SharedPtr msg) { imu_process_func(msg, lidar_imu_file_); });

        px4_imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/mavros/imu/data_raw", qos, [this, imu_process_func](const sensor_msgs::msg::Imu::SharedPtr msg) { imu_process_func(msg, px4_imu_file_); });

        RCLCPP_INFO(this->get_logger(), "纯净数据集录制节点已启动！正在接收 CustomMsg 点云及图像...");
    }

    ~CameraImuRecorderNode() {
        if (img_ts_file_.is_open()) img_ts_file_.close();
        if (lidar_ts_file_.is_open()) lidar_ts_file_.close();
        if (oak_imu_file_.is_open()) oak_imu_file_.close();
        if (lidar_imu_file_.is_open()) lidar_imu_file_.close();
        if (px4_imu_file_.is_open()) px4_imu_file_.close();
        RCLCPP_INFO(this->get_logger(), "节点安全关闭，当前序列数据已保存完毕。");
    }

private:
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
        if (img_ts_file_.is_open()) {
            double timestamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
            try {
                cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
                std::stringstream ss;
                ss << std::fixed << std::setprecision(6) << timestamp;
                std::string filename = ss.str() + ".png";
                cv::imwrite(image_dir_ + filename, cv_ptr->image);
                img_ts_file_ << std::fixed << std::setprecision(6) << timestamp << " " << filename << "\n";
                
                image_count_++;
                if (image_count_ % 30 == 0) RCLCPP_INFO(this->get_logger(), "已保存 %d 张 RGB 图像...", image_count_);
            } catch (cv_bridge::Exception& e) {
                RCLCPP_ERROR(this->get_logger(), "cv_bridge 异常: %s", e.what());
            }
        }
    }

    // 全新的 CustomMsg 处理逻辑：保存为无损 CSV
    void lidar_callback(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg) {
        if (lidar_ts_file_.is_open()) {
            // 使用 header 的时间戳作为文件名基准
            double timestamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
            
            std::stringstream ss;
            ss << std::fixed << std::setprecision(6) << timestamp;
            std::string filename = ss.str() + ".csv";
            std::string filepath = lidar_dir_ + filename;

            // 打开 CSV 文件并写入
            std::ofstream csv_file(filepath);
            if (csv_file.is_open()) {
                // 写入特征表头
                csv_file << "x,y,z,reflectivity,tag,line,offset_time\n";
                
                // 遍历 CustomMsg 里的每一个点，完整保留其内部属性
                for (const auto& point : msg->points) {
                    csv_file << std::fixed << std::setprecision(4)
                             << point.x << "," 
                             << point.y << "," 
                             << point.z << ","
                             << static_cast<int>(point.reflectivity) << ","
                             << static_cast<int>(point.tag) << ","
                             << static_cast<int>(point.line) << ","
                             << point.offset_time << "\n";
                }
                csv_file.close();
            }

            // 记录时间戳和对应的文件名
            lidar_ts_file_ << std::fixed << std::setprecision(6) << timestamp << " " << filename << "\n";

            lidar_count_++;
            if (lidar_count_ % 50 == 0) RCLCPP_INFO(this->get_logger(), "已保存 %d 帧无损 Livox CSV 点云...", lidar_count_);
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr lidar_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr oak_imu_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr lidar_imu_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr px4_imu_sub_;

    std::ofstream img_ts_file_, lidar_ts_file_, oak_imu_file_, lidar_imu_file_, px4_imu_file_;
    std::string image_dir_, lidar_dir_;
    int image_count_, lidar_count_;
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    std::string dataset_name = "default_data"; 
    std::vector<std::string> args = rclcpp::remove_ros_arguments(argc, argv);
    if (args.size() > 1) {
        dataset_name = args[1]; 
    } else {
        RCLCPP_WARN(rclcpp::get_logger("camera_imu_recorder"), 
            "\n=======================================================\n"
            "未传入自定义数据集名称！数据将被保存至 /log/default_data/ \n"
            "=======================================================");
    }
    rclcpp::spin(std::make_shared<CameraImuRecorderNode>(dataset_name));
    rclcpp::shutdown();
    return 0;
}