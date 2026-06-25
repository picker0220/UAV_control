#!/usr/bin/env python3
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, Imu, CameraInfo, PointCloud2
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from common.core_types import SensorData


class SensorSyncNode(Node):
    def __init__(self):
        super().__init__('sensor_sync_node')

        self.last_imu_time = None
        self.last_lidar_time = None
        self.last_camera_time = None
        self.last_depth_time = None
        self.last_gimbal_time = None

        self.imu_timestamps = []
        self.lidar_timestamps = []
        self.camera_timestamps = []

        # 话题参数
        self.imu_topic = self.declare_parameter('imu_topic', '/imu').value
        self.lidar_topic = self.declare_parameter('lidar_topic', '/cloud_registered').value
        self.rgb_topic = self.declare_parameter('rgb_topic', '/color/image').value
        self.depth_topic = self.declare_parameter('depth_topic', '/stereo/depth').value
        self.camera_info_topic = self.declare_parameter('camera_info_topic', '/color/camera_info').value
        self.gimbal_topic = self.declare_parameter('gimbal_topic', '/mavros/mount_control/orientation').value

        # LiDAR 主时钟同步参数
        self.sync_tolerance = float(self.declare_parameter('sync_tolerance', 0.05).value)
        self.imu_window = float(self.declare_parameter('imu_window', 0.1).value)
        self.rgb_buffer_size = int(self.declare_parameter('rgb_buffer_size', 30).value)
        self.depth_buffer_size = int(self.declare_parameter('depth_buffer_size', 30).value)
        self.imu_buffer_size = int(self.declare_parameter('imu_buffer_size', 400).value)
        self.gimbal_buffer_size = int(self.declare_parameter('gimbal_buffer_size', 100).value)

        self.synced_imu_pub = self.create_publisher(Imu, '/control_function/synced/imu', 10)
        self.synced_cloud_pub = self.create_publisher(PointCloud2, '/control_function/synced/cloud', 10)
        self.synced_depth_pub = self.create_publisher(Image, '/control_function/synced/depth', 10)
        self.synced_rgb_pub = self.create_publisher(Image, '/control_function/synced/rgb', 10)
        self.sensor_health_pub = self.create_publisher(String, '/control_function/sensor_health', 10)

        self.camera_info = None
        self.current_gimbal_angle = (0.0, 0.0, 0.0)
        self.rgb_buffer = deque(maxlen=self.rgb_buffer_size)
        self.depth_buffer = deque(maxlen=self.depth_buffer_size)
        self.imu_buffer = deque(maxlen=self.imu_buffer_size)
        self.gimbal_buffer = deque(maxlen=self.gimbal_buffer_size)

        qos_reliable = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
        qos_sensor = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=10)

        self.create_subscription(Imu, self.imu_topic, self.imu_callback, qos_sensor)
        self.create_subscription(PointCloud2, self.lidar_topic, self.lidar_callback, qos_sensor)
        self.create_subscription(Image, self.rgb_topic, self.rgb_callback, qos_reliable)
        self.create_subscription(Image, self.depth_topic, self.depth_callback, qos_reliable)
        self.create_subscription(CameraInfo, self.camera_info_topic, self.camera_info_callback, qos_reliable)
        self.create_subscription(PoseStamped, self.gimbal_topic, self.gimbal_callback, qos_reliable)

        self.create_timer(1.0, self.check_sensor_health)
        self.get_logger().info(
            'SensorSyncNode started with LiDAR-master sync: '
            f'imu={self.imu_topic}, lidar={self.lidar_topic}, '
            f'rgb={self.rgb_topic}, depth={self.depth_topic}, '
            f'camera_info={self.camera_info_topic}, '
            f'sync_tolerance={self.sync_tolerance:.3f}s, imu_window={self.imu_window:.3f}s')

    def imu_callback(self, msg: Imu):
        self.last_imu_time = self.get_timestamp(msg.header.stamp)
        self.imu_timestamps.append(self.last_imu_time)
        self.imu_buffer.append((self.last_imu_time, msg))
        self.detect_imu_anomaly(msg)

    def lidar_callback(self, msg: PointCloud2):
        self.last_lidar_time = self.get_timestamp(msg.header.stamp)
        self.lidar_timestamps.append(self.last_lidar_time)
        self.detect_lidar_anomaly(msg)
        self.try_publish_synced_bundle(msg, self.last_lidar_time)

    def rgb_callback(self, msg: Image):
        self.last_camera_time = self.get_timestamp(msg.header.stamp)
        self.camera_timestamps.append(self.last_camera_time)
        self.rgb_buffer.append((self.last_camera_time, msg))

    def depth_callback(self, msg: Image):
        self.last_depth_time = self.get_timestamp(msg.header.stamp)
        self.depth_buffer.append((self.last_depth_time, msg))

    def camera_info_callback(self, msg: CameraInfo):
        self.camera_info = msg

    def gimbal_callback(self, msg: PoseStamped):
        stamp = self.get_timestamp(msg.header.stamp)
        self.last_gimbal_time = stamp
        self.current_gimbal_angle = (0.0, 0.0, 0.0)
        self.gimbal_buffer.append((stamp, msg))

    def get_timestamp(self, stamp) -> float:
        return stamp.sec + stamp.nanosec / 1e9

    def detect_imu_anomaly(self, msg: Imu):
        if hasattr(self, 'last_imu'):
            dx = abs(msg.angular_velocity.x - self.last_imu.angular_velocity.x)
            dy = abs(msg.angular_velocity.y - self.last_imu.angular_velocity.y)
            dz = abs(msg.angular_velocity.z - self.last_imu.angular_velocity.z)
            if dx > 10.0 or dy > 10.0 or dz > 10.0:
                self.get_logger().warn('IMU angular velocity spike detected')
        self.last_imu = msg

    def detect_lidar_anomaly(self, msg: PointCloud2):
        point_count = msg.width * msg.height
        if point_count < 100:
            self.get_logger().warn(f'Point cloud too sparse: {point_count}')

    def find_nearest_msg(self, buffer: deque, target_time: float):
        if not buffer:
            return None, None
        nearest = min(buffer, key=lambda item: abs(item[0] - target_time))
        return nearest

    def get_imu_window_msgs(self, target_time: float):
        window_start = target_time - self.imu_window
        return [msg for stamp, msg in self.imu_buffer if window_start <= stamp <= target_time]

    def try_publish_synced_bundle(self, lidar_msg: PointCloud2, lidar_time: float):
        rgb_stamp, rgb_msg = self.find_nearest_msg(self.rgb_buffer, lidar_time)
        depth_stamp, depth_msg = self.find_nearest_msg(self.depth_buffer, lidar_time)
        gimbal_stamp, gimbal_msg = self.find_nearest_msg(self.gimbal_buffer, lidar_time)
        imu_msgs = self.get_imu_window_msgs(lidar_time)

        missing = []
        if rgb_msg is None or abs(rgb_stamp - lidar_time) > self.sync_tolerance:
            missing.append('RGB')
        if depth_msg is None or abs(depth_stamp - lidar_time) > self.sync_tolerance:
            missing.append('DEPTH')
        if len(imu_msgs) == 0:
            missing.append('IMU_WINDOW')
        if gimbal_msg is None or abs(gimbal_stamp - lidar_time) > self.sync_tolerance:
            missing.append('GIMBAL')

        if missing:
            self.get_logger().warn(
                f'LiDAR sync skipped at t={lidar_time:.3f}, missing={"|".join(missing)}',
                throttle_duration_sec=2.0)
            return

        self.synced_cloud_pub.publish(lidar_msg)
        self.synced_rgb_pub.publish(rgb_msg)
        self.synced_depth_pub.publish(depth_msg)
        self.synced_imu_pub.publish(imu_msgs[-1])

    def check_sensor_health(self):
        now = self.get_clock().now().nanoseconds / 1e9
        health_msg = String()
        health_msg.data = ''
        health_msg.data += 'IMU_DELAY|' if self.last_imu_time and (now - self.last_imu_time) > 0.1 else 'IMU_OK|'
        health_msg.data += 'LIDAR_DELAY|' if self.last_lidar_time and (now - self.last_lidar_time) > 0.2 else 'LIDAR_OK|'
        health_msg.data += 'CAMERA_DELAY|' if self.last_camera_time and (now - self.last_camera_time) > 0.1 else 'CAMERA_OK|'
        health_msg.data += 'DEPTH_DELAY|' if self.last_depth_time and (now - self.last_depth_time) > 0.2 else 'DEPTH_OK|'
        health_msg.data += 'GIMBAL_DELAY|' if self.last_gimbal_time and (now - self.last_gimbal_time) > 0.2 else 'GIMBAL_OK|'
        self.sensor_health_pub.publish(health_msg)

    def get_synced_sensor_data(self) -> SensorData:
        return SensorData(
            timestamp=self.get_clock().now().nanoseconds / 1e9,
            imu_ok=self.last_imu_time is not None,
            lidar_ok=self.last_lidar_time is not None,
            camera_ok=self.last_camera_time is not None,
            rgb_depth_ok=self.last_depth_time is not None,
            gimbal_angle=self.current_gimbal_angle,
        )


def main(args=None):
    rclpy.init(args=args)
    node = SensorSyncNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
