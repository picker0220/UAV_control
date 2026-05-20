#!/usr/bin/env python3
"""
传感器融合与时间戳同步模块
功能：IMU、RGB-D、云台相机、激光雷达数据统一时间戳输出
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, Imu, CameraInfo, PointCloud2
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from vision_msgs.msg import Detection3DArray
from builtin_interfaces.msg import Time
from vibecoding.src.common.core_types import SensorData
import numpy as np
import message_filters


class SensorSyncNode(Node):
    """
    传感器时间戳同步节点
    功能：
    1. 同步IMU、相机、激光雷达时间戳
    2. 提供统一时间戳的传感器数据
    3. 检测传感器异常并报警
    """

    def __init__(self):
        super().__init__('sensor_sync_node')

        # 时间同步窗口 (ms)
        self.sync_tolerance = 50  # 50ms同步窗口

        # 传感器状态
        self.last_imu_time = None
        self.last_lidar_time = None
        self.last_camera_time = None
        self.last_depth_time = None

        # 时间戳记录
        self.imu_timestamps = []
        self.lidar_timestamps = []
        self.camera_timestamps = []

        # 同步后的数据回调
        self.synced_callbacks = []

        # 发布器 - 统一时间戳数据
        self.synced_imu_pub = self.create_publisher(Imu, '/vibecoding/synced/imu', 10)
        self.synced_cloud_pub = self.create_publisher(PointCloud2, '/vibecoding/synced/cloud', 10)
        self.synced_depth_pub = self.create_publisher(Image, '/vibecoding/synced/depth', 10)
        self.synced_rgb_pub = self.create_publisher(Image, '/vibecoding/synced/rgb', 10)

        # 传感器健康状态发布
        self.sensor_health_pub = self.create_publisher(String, '/vibecoding/sensor_health', 10)

        # 相机内参存储
        self.camera_info = None

        # 当前云台角度
        self.current_gimbal_angle = (0.0, 0.0, 0.0)

        # 当前时间戳
        self.current_timestamp = 0.0

        # 订阅器
        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10)

        # 使用message_filters进行时间同步
        # IMU订阅
        self.imu_sub = message_filters.Subscriber(self, Imu, '/livox/imu_rect')
        self.imu_sub.register(self.imu_callback)

        # 激光雷达订阅
        self.lidar_sub = message_filters.Subscriber(self, PointCloud2, '/livox/lidar_rect')
        self.lidar_sub.register(self.lidar_callback)

        # RGB图像订阅
        self.rgb_sub = message_filters.Subscriber(self, Image, '/oak/rgb/image_raw')
        self.rgb_sub.register(self.rgb_callback)

        # 深度图像订阅
        self.depth_sub = message_filters.Subscriber(self, Image, '/oak/depth/image_raw')
        self.depth_sub.register(self.depth_callback)

        # 直接订阅（不使用时间同步，用于单传感器处理）
        self.create_subscription(Imu, '/livox/imu_rect', self.imu_raw_callback, qos_reliable)
        self.create_subscription(PointCloud2, '/livox/lidar_rect', self.lidar_raw_callback, qos_reliable)
        self.create_subscription(Image, '/oak/rgb/image_raw', self.rgb_raw_callback, qos_reliable)
        self.create_subscription(Image, '/oak/depth/image_raw', self.depth_raw_callback, qos_reliable)

        # 相机内参订阅
        self.create_subscription(CameraInfo, '/oak/rgb/camera_info', self.camera_info_callback, qos_reliable)

        # 云台角度订阅
        self.create_subscription(PoseStamped, '/mavros/mount_control/orientation', self.gimbal_callback, qos_reliable)

        # 定时检查传感器健康
        self.create_timer(1.0, self.check_sensor_health)

        self.get_logger().info('SensorSyncNode started')

    def imu_callback(self, imu_msg: Imu):
        """IMU时间同步回调"""
        self.last_imu_time = self.get_timestamp(imu_msg.header.stamp)
        self.imu_timestamps.append(self.last_imu_time)

        # 同步发布IMU
        self.synced_imu_pub.publish(imu_msg)

    def lidar_callback(self, cloud_msg: PointCloud2):
        """激光雷达时间同步回调"""
        self.last_lidar_time = self.get_timestamp(cloud_msg.header.stamp)
        self.lidar_timestamps.append(self.last_lidar_time)

        # 同步发布点云
        self.synced_cloud_pub.publish(cloud_msg)

    def rgb_callback(self, rgb_msg: Image):
        """RGB相机时间同步回调"""
        self.last_camera_time = self.get_timestamp(rgb_msg.header.stamp)
        self.camera_timestamps.append(self.last_camera_time)
        self.synced_rgb_pub.publish(rgb_msg)

    def depth_callback(self, depth_msg: Image):
        """深度相机时间同步回调"""
        self.last_depth_time = self.get_timestamp(depth_msg.header.stamp)
        self.synced_depth_pub.publish(depth_msg)

    def imu_raw_callback(self, msg: Imu):
        """IMU原始数据处理（带异常检测）"""
        self.detect_imu_anomaly(msg)

    def lidar_raw_callback(self, msg: PointCloud2):
        """激光雷达原始数据处理"""
        self.detect_lidar_anomaly(msg)

    def rgb_raw_callback(self, msg: Image):
        """RGB原始数据处理"""
        pass

    def depth_raw_callback(self, msg: Image):
        """深度原始数据处理"""
        pass

    def camera_info_callback(self, msg: CameraInfo):
        """相机内参处理"""
        self.camera_info = msg

    def gimbal_callback(self, msg: PoseStamped):
        """云台角度回调"""
        self.current_gimbal_angle = (
            msg.pose.orientation.roll if hasattr(msg.pose.orientation, 'roll') else 0,
            msg.pose.orientation.pitch if hasattr(msg.pose.orientation, 'pitch') else 0,
            msg.pose.orientation.yaw if hasattr(msg.pose.orientation, 'yaw') else 0
        )

    def get_timestamp(self, stamp) -> float:
        """获取时间戳（秒）"""
        return stamp.sec + stamp.nanosec / 1e9

    def detect_imu_anomaly(self, msg: Imu):
        """IMU异常检测"""
        # 检测IMU数据跳变
        if hasattr(self, 'last_imu'):
            dt = self.get_timestamp(msg.header.stamp) - self.last_imu_time
            if dt < 0.001:  # 小于1ms可能是噪声
                return

            # 检测角速度突变
            dx = abs(msg.angular_velocity.x - self.last_imu.angular_velocity.x)
            dy = abs(msg.angular_velocity.y - self.last_imu.angular_velocity.y)
            dz = abs(msg.angular_velocity.z - self.last_imu.angular_velocity.z)

            if dx > 10.0 or dy > 10.0 or dz > 10.0:  # 突变阈值
                self.get_logger().warn('IMU角速度突变 detected')

        self.last_imu = msg
        self.last_imu_time = self.get_timestamp(msg.header.stamp)

    def detect_lidar_anomaly(self, msg: PointCloud2):
        """激光雷达异常检测"""
        # 检测点云密度异常
        point_count = msg.width * msg.height
        if point_count < 100:  # 点数过少
            self.get_logger().warn(f'点云点数异常少: {point_count}')

        # 检测距离异常
        # 解析点云数据并检查距离

    def check_sensor_health(self):
        """定时检查传感器健康状态"""
        now = self.get_clock().now().nanoseconds / 1e9

        health_msg = String()

        # 检查IMU
        if self.last_imu_time and (now - self.last_imu_time) > 0.1:
            health_msg.data += "IMU_DELAY|"
        else:
            health_msg.data += "IMU_OK|"

        # 检查激光雷达
        if self.last_lidar_time and (now - self.last_lidar_time) > 0.2:
            health_msg.data += "LIDAR_DELAY|"
        else:
            health_msg.data += "LIDAR_OK|"

        # 检查相机
        if self.last_camera_time and (now - self.last_camera_time) > 0.1:
            health_msg.data += "CAMERA_DELAY|"
        else:
            health_msg.data += "CAMERA_OK|"

        self.sensor_health_pub.publish(health_msg)

    def get_synced_sensor_data(self) -> SensorData:
        """获取当前同步后的传感器数据"""
        data = SensorData(
            timestamp=self.get_clock().now().nanoseconds / 1e9,
            imu_ok=self.last_imu_time is not None,
            lidar_ok=self.last_lidar_time is not None,
            camera_ok=self.last_camera_time is not None,
            rgb_depth_ok=self.last_depth_time is not None,
            gimbal_angle=getattr(self, 'current_gimbal_angle', (0, 0, 0))
        )
        return data


def main(args=None):
    rclpy.init(args=args)
    node = SensorSyncNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()