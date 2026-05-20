#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>

class MapSaver : public rclcpp::Node {
public:
    MapSaver() : Node("map_saver_node") {
        // 订阅全量地图话题
        sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/Laser_map", 10, std::bind(&MapSaver::callback, this, std::placeholders::_1));
        RCLCPP_INFO(this->get_logger(), "正在等待 /Laser_map 话题数据... 收到后将保存并退出。");
    }

private:
    void callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        pcl::PointCloud<pcl::PointXYZI> cloud;
        pcl::fromROSMsg(*msg, cloud);
        
        std::string filename = "final_full_map.pcd";
        pcl::io::savePCDFileBinary(filename, cloud);
        
        RCLCPP_INFO(this->get_logger(), "地图已成功保存至: %s", filename.c_str());
        RCLCPP_INFO(this->get_logger(), "点云数量: %zu", cloud.points.size());
        rclcpp::shutdown();
    }
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MapSaver>());
    return 0;
}
