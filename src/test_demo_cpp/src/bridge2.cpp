#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <queue>

using namespace std::chrono_literals;

// --- 辅助类：滑动窗口滤波器 ---
class SlidingWindowAverage {
public:
    SlidingWindowAverage(int windowSize) : windowSize(windowSize), windowSum(0.0), windowAvg(0.0) {}

    double addData(double newData) {
        // 突变检测：如果新数据与队尾数据偏差过大，重置队列
        if (!dataQueue.empty() && std::fabs(newData - dataQueue.back()) > 0.01) {
            std::queue<double> empty;
            std::swap(dataQueue, empty);
            windowSum = 0.0;
        }

        dataQueue.push(newData);
        windowSum += newData;

        if (dataQueue.size() > (size_t)windowSize) {
            windowSum -= dataQueue.front();
            dataQueue.pop();
        }

        if (!dataQueue.empty()) {
            windowAvg = windowSum / dataQueue.size();
        }
        return windowAvg;
    }

    size_t get_size() const { return dataQueue.size(); }
    double get_avg() const { return windowAvg; }

private:
    int windowSize;
    double windowSum;
    double windowAvg;
    std::queue<double> dataQueue;
};

// --- 主节点类 ---
class VinsToMavrosNode : public rclcpp::Node
{
public:
    VinsToMavrosNode() : Node("vins_to_mavros"), swa_(8) // 窗口大小设为8
    {
        // 1. 创建订阅者
        // 订阅 VINS/FAST-LIO 的里程计
        sub_vins_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/Odometry", 10, 
            std::bind(&VinsToMavrosNode::vins_callback, this, std::placeholders::_1));

        // 订阅 PX4 的里程计 (用于获取初始航向)
        // 使用 SensorDataQoS 以匹配飞控的高频数据发布策略 (Best Effort)
        sub_px4_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/mavros/local_position/odom", rclcpp::SensorDataQoS(), 
            std::bind(&VinsToMavrosNode::px4_odom_callback, this, std::placeholders::_1));

        // 2. 创建发布者
        pub_vision_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/mavros/vision_pose/pose", 10);

        // 3. 创建定时器 (20Hz -> 50ms)
        timer_ = this->create_wall_timer(
            50ms, std::bind(&VinsToMavrosNode::timer_callback, this));

        RCLCPP_INFO(this->get_logger(), "VinsToMavros Node Started. Waiting for stable yaw...");
    }

private:
    // --- 回调函数 ---
    void vins_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        p_lidar_body_ = Eigen::Vector3d(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
        q_mav_ = Eigen::Quaterniond(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x, msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
        has_vins_data_ = true;
    }

    void px4_odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        Eigen::Quaterniond q_px4(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x, msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
        double current_yaw = fromQuaternion2yaw(q_px4);
        swa_.addData(current_yaw);
    }

    // --- 定时器主逻辑 ---
    void timer_callback()
    {
        // 如果还没收到 VINS 数据，不处理
        if (!has_vins_data_) return;

        // 1. 初始化阶段：计算对齐矩阵
        if (!init_flag_) {
            if (swa_.get_size() == 8) { // 窗口已满，说明数据稳定
                double init_yaw = swa_.get_avg();
                
                // 构建只包含 Yaw 旋转的四元数
                init_q_ = Eigen::AngleAxisd(init_yaw, Eigen::Vector3d::UnitZ()) 
                        * Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitY()) 
                        * Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitX());
                
                init_flag_ = true;
                RCLCPP_INFO(this->get_logger(), "Initialization Finished! Yaw aligned to: %.2f rad", init_yaw);
            } else {
                return; // 等待初始化完成
            }
        }

        // 2. 运行阶段：坐标变换并发布
        if (init_flag_) {
            geometry_msgs::msg::PoseStamped vision;
            vision.header.stamp = this->now();
            vision.header.frame_id = "map"; // 或者 "odom"

            // --- [关键修复] 同时旋转位置和姿态 ---
            
            // A. 位置旋转: P_enu = R_init * P_body
            Eigen::Vector3d p_enu = init_q_ * p_lidar_body_;
            
            // B. 姿态旋转: Q_enu = Q_init * Q_body
            // 原代码这里漏了乘法，会导致炸机！
            Eigen::Quaterniond q_enu = init_q_ * q_mav_;

            // 赋值
            vision.pose.position.x = p_enu.x();
            vision.pose.position.y = p_enu.y();
            vision.pose.position.z = p_enu.z();

            vision.pose.orientation.x = q_enu.x();
            vision.pose.orientation.y = q_enu.y();
            vision.pose.orientation.z = q_enu.z();
            vision.pose.orientation.w = q_enu.w();

            pub_vision_->publish(vision);

            // 调试打印 (可选，降低频率打印)
            // RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
            //     "Pub Pose: [%.2f, %.2f, %.2f]", p_enu.x(), p_enu.y(), p_enu.z());
        }
    }

    // --- 辅助函数 ---
    double fromQuaternion2yaw(Eigen::Quaterniond q)
    {
        return atan2(2 * (q.x()*q.y() + q.w()*q.z()), q.w()*q.w() + q.x()*q.x() - q.y()*q.y() - q.z()*q.z());
    }

    // --- 成员变量 ---
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_vins_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_px4_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_vision_;
    rclcpp::TimerBase::SharedPtr timer_;

    SlidingWindowAverage swa_;
    
    bool init_flag_ = false;
    bool has_vins_data_ = false;
    
    Eigen::Vector3d p_lidar_body_;
    Eigen::Quaterniond q_mav_;
    Eigen::Quaterniond init_q_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<VinsToMavrosNode>());
    rclcpp::shutdown();
    return 0;
}