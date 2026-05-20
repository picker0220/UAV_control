#include <cmath>
#include <array>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "livox_ros_driver2/msg/custom_msg.hpp"

class LivoxInputRectifyNode : public rclcpp::Node
{
public:
  LivoxInputRectifyNode()
  : Node("livox_input_rectify_node")
  {
    input_imu_topic_ = this->declare_parameter<std::string>("input_imu_topic", "/livox/imu");
    output_imu_topic_ = this->declare_parameter<std::string>("output_imu_topic", "/livox/imu_rect");

    input_lidar_topic_ = this->declare_parameter<std::string>("input_lidar_topic", "/livox/lidar");
    output_lidar_topic_ = this->declare_parameter<std::string>("output_lidar_topic", "/livox/lidar_rect");

    output_imu_frame_ = this->declare_parameter<std::string>("output_imu_frame", "livox_imu_rect");
    output_lidar_frame_ = this->declare_parameter<std::string>("output_lidar_frame", "livox_lidar_rect");

    roll_ = this->declare_parameter<double>("roll", 0.0);
    pitch_ = this->declare_parameter<double>("pitch", 0.0);
    yaw_ = this->declare_parameter<double>("yaw", 0.0);

    buildRotationMatrix(roll_, pitch_, yaw_);

    RCLCPP_INFO(this->get_logger(), "LivoxInputRectifyNode C++ started.");
    RCLCPP_INFO(this->get_logger(), "IMU   : %s -> %s",
                input_imu_topic_.c_str(), output_imu_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "LiDAR : %s -> %s",
                input_lidar_topic_.c_str(), output_lidar_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "RPY(rad): roll=%.6f, pitch=%.6f, yaw=%.6f",
                roll_, pitch_, yaw_);

    RCLCPP_INFO(
      this->get_logger(),
      "R = [[%.6f, %.6f, %.6f], [%.6f, %.6f, %.6f], [%.6f, %.6f, %.6f]]",
      R_[0][0], R_[0][1], R_[0][2],
      R_[1][0], R_[1][1], R_[1][2],
      R_[2][0], R_[2][1], R_[2][2]
    );

    /*
      订阅 Livox 原始 topic：
      使用 SensorDataQoS，兼容 Livox driver 常见的 BEST_EFFORT 发布方式。

      发布给 FAST_LIO2：
      使用 RELIABLE，解决 FAST_LIO2 的 QoS 不兼容问题。

      注意：
      callback group 不要用 Reentrant。
      如果 LiDAR callback 并发执行，可能出现新帧先发布、旧帧后发布，
      FAST_LIO2 就会检测到 lidar loop back。
    */
    auto sub_qos = rclcpp::SensorDataQoS();

    auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(20));
    pub_qos.reliable();
    pub_qos.durability_volatile();

    imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(
      output_imu_topic_,
      pub_qos
    );

    lidar_pub_ = this->create_publisher<livox_ros_driver2::msg::CustomMsg>(
      output_lidar_topic_,
      pub_qos
    );

    imu_callback_group_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive
    );

    lidar_callback_group_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive
    );

    rclcpp::SubscriptionOptions imu_options;
    imu_options.callback_group = imu_callback_group_;

    rclcpp::SubscriptionOptions lidar_options;
    lidar_options.callback_group = lidar_callback_group_;

    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      input_imu_topic_,
      sub_qos,
      std::bind(&LivoxInputRectifyNode::imuCallback, this, std::placeholders::_1),
      imu_options
    );

    lidar_sub_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
      input_lidar_topic_,
      sub_qos,
      std::bind(&LivoxInputRectifyNode::lidarCallback, this, std::placeholders::_1),
      lidar_options
    );
  }

private:
  void buildRotationMatrix(double roll, double pitch, double yaw)
  {
    const double cr = std::cos(roll);
    const double sr = std::sin(roll);
    const double cp = std::cos(pitch);
    const double sp = std::sin(pitch);
    const double cy = std::cos(yaw);
    const double sy = std::sin(yaw);

    // R = Rz(yaw) * Ry(pitch) * Rx(roll)
    R_[0][0] = cy * cp;
    R_[0][1] = cy * sp * sr - sy * cr;
    R_[0][2] = cy * sp * cr + sy * sr;

    R_[1][0] = sy * cp;
    R_[1][1] = sy * sp * sr + cy * cr;
    R_[1][2] = sy * sp * cr - cy * sr;

    R_[2][0] = -sp;
    R_[2][1] = cp * sr;
    R_[2][2] = cp * cr;
  }

  std::array<double, 3> rotateVector(double x, double y, double z) const
  {
    std::array<double, 3> out;

    out[0] = R_[0][0] * x + R_[0][1] * y + R_[0][2] * z;
    out[1] = R_[1][0] * x + R_[1][1] * y + R_[1][2] * z;
    out[2] = R_[2][0] * x + R_[2][1] * y + R_[2][2] * z;

    return out;
  }

  std::array<double, 9> rotateCovariance(const std::array<double, 9> & cov_in) const
  {
    if (cov_in[0] == -1.0) {
      return cov_in;
    }

    double C[3][3];
    double RC[3][3];
    double RCRt[3][3];

    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        C[i][j] = cov_in[i * 3 + j];
      }
    }

    // RC = R * C
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        RC[i][j] = 0.0;
        for (int k = 0; k < 3; ++k) {
          RC[i][j] += R_[i][k] * C[k][j];
        }
      }
    }

    // RCRt = RC * R^T
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        RCRt[i][j] = 0.0;
        for (int k = 0; k < 3; ++k) {
          RCRt[i][j] += RC[i][k] * R_[j][k];
        }
      }
    }

    std::array<double, 9> cov_out;
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        cov_out[i * 3 + j] = RCRt[i][j];
      }
    }

    return cov_out;
  }

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    sensor_msgs::msg::Imu out;

    out.header = msg->header;
    out.header.frame_id = output_imu_frame_;

    // Livox 原始 IMU 的 orientation 一般无效。
    // FAST_LIO2 主要使用 angular_velocity 和 linear_acceleration。
    out.orientation = msg->orientation;
    out.orientation_covariance = msg->orientation_covariance;

    auto w = rotateVector(
      msg->angular_velocity.x,
      msg->angular_velocity.y,
      msg->angular_velocity.z
    );

    auto a = rotateVector(
      msg->linear_acceleration.x,
      msg->linear_acceleration.y,
      msg->linear_acceleration.z
    );

    out.angular_velocity.x = w[0];
    out.angular_velocity.y = w[1];
    out.angular_velocity.z = w[2];

    out.linear_acceleration.x = a[0];
    out.linear_acceleration.y = a[1];
    out.linear_acceleration.z = a[2];

    out.angular_velocity_covariance = rotateCovariance(msg->angular_velocity_covariance);
    out.linear_acceleration_covariance = rotateCovariance(msg->linear_acceleration_covariance);

    imu_pub_->publish(out);
  }

  void lidarCallback(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg)
  {
    livox_ros_driver2::msg::CustomMsg out = *msg;

    out.header = msg->header;
    out.header.frame_id = output_lidar_frame_;

    for (auto & p : out.points) {
      auto xyz = rotateVector(
        static_cast<double>(p.x),
        static_cast<double>(p.y),
        static_cast<double>(p.z)
      );

      p.x = static_cast<float>(xyz[0]);
      p.y = static_cast<float>(xyz[1]);
      p.z = static_cast<float>(xyz[2]);
    }

    lidar_pub_->publish(out);
  }

private:
  std::string input_imu_topic_;
  std::string output_imu_topic_;
  std::string input_lidar_topic_;
  std::string output_lidar_topic_;
  std::string output_imu_frame_;
  std::string output_lidar_frame_;

  double roll_;
  double pitch_;
  double yaw_;

  double R_[3][3];

  rclcpp::CallbackGroup::SharedPtr imu_callback_group_;
  rclcpp::CallbackGroup::SharedPtr lidar_callback_group_;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr lidar_pub_;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr lidar_sub_;
};


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<LivoxInputRectifyNode>();

  rclcpp::executors::MultiThreadedExecutor executor(
    rclcpp::ExecutorOptions(),
    2
  );

  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}