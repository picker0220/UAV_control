#!/usr/bin/env python3
"""
云台与相机控制模块
功能：俯仰角控制、定点观察、巡检跟拍、视角预设、画面稳定
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped, Quaternion
from sensor_msgs.msg import Image, RegionOfInterest
from mavros_msgs.msg import MountControl, CommandLong
from std_msgs.msg import Float64, Bool, String
import math
from enum import Enum, auto


class GimbalMode(Enum):
    """云台模式"""
    MANUAL = auto()        # 手动控制
    AUTO_FOLLOW = auto()  # 自动跟随（锁定目标）
    PATROL = auto()       # 巡检模式（按预设轨迹）
    POINT_OBSERVE = auto()  # 定点观察
    TRACKING = auto()     # 跟拍模式


class GimbalControllerNode(Node):
    """
    云台控制节点
    """

    def __init__(self):
        super().__init__('gimbal_controller_node')

        # 云台状态
        self.gimbal_mode = GimbalMode.MANUAL
        self.current_angle = (0.0, 0.0, 0.0)  # roll, pitch, yaw
        self.target_angle = (0.0, 0.0, 0.0)
        self.is_stabilized = True

        # 预设视角
        self.presets = {
            'level': (0.0, 0.0, 0.0),       # 水平视角
            'down30': (0.0, -30.0, 0.0),   # 下倾30度
            'down45': (0.0, -45.0, 0.0),   # 下倾45度
            'down60': (0.0, -60.0, 0.0),   # 下倾60度
            'front30': (0.0, 30.0, 0.0),   # 前倾30度
        }

        # 巡检参数
        self.patrol_speed = 30.0  # 度/秒
        self.current_patrol_index = 0
        self.patrol_points = []

        # 跟踪目标
        self.tracked_target_pose = None
        self.track_enabled = False

        # 发布器
        self.mount_control_pub = self.create_publisher(MountControl, '/mavros/mount_control/mount_cmd', 10)
        self.gimbal_angle_pub = self.create_publisher(PoseStamped, '/vibecoding/gimbal/angle', 10)
        self.camera_mode_pub = self.create_publisher(String, '/vibecoding/camera/mode', 10)

        # 订阅器
        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10)

        self.create_subscription(PoseStamped, '/mavros/mount_control/orientation', self.gimbal_feedback_callback, qos_reliable)
        self.create_subscription(Float64, '/vibecoding/gimbal/pitch_command', self.pitch_command_callback, qos_reliable)
        self.create_subscription(String, '/vibecoding/gimbal/preset_command', self.preset_command_callback, qos_reliable)
        self.create_subscription(PoseStamped, '/vibecoding/gimbal/target_pose', self.target_pose_callback, qos_reliable)
        self.create_subscription(Bool, '/vibecoding/gimbal/track_enable', self.track_enable_callback, qos_reliable)

        # 定时控制
        self.create_timer(0.05, self.gimbal_control_loop)

        self.get_logger().info('GimbalControllerNode started')

    def gimbal_feedback_callback(self, msg: PoseStamped):
        """云台角度反馈"""
        # 从四元数转换为欧拉角
        q = msg.pose.orientation
        roll, pitch, yaw = self.quaternion_to_euler(q.x, q.y, q.z, q.w)
        self.current_angle = (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))

    def pitch_command_callback(self, msg: Float64):
        """俯仰角命令"""
        target_pitch = math.degrees(msg.data)
        self.target_angle = (self.target_angle[0], target_pitch, self.target_angle[2])
        self.gimbal_mode = GimbalMode.MANUAL

    def preset_command_callback(self, msg: String):
        """预设视角命令"""
        preset_name = msg.data.lower()
        if preset_name in self.presets:
            self.target_angle = self.presets[preset_name]
            self.get_logger().info(f'切换到预设视角: {preset_name}')
        elif preset_name == 'patrol_start':
            self.start_patrol_mode()
        elif preset_name == 'patrol_stop':
            self.stop_patrol_mode()
        elif preset_name == 'follow_start':
            self.gimbal_mode = GimbalMode.AUTO_FOLLOW
        elif preset_name == 'follow_stop':
            self.gimbal_mode = GimbalMode.MANUAL

    def target_pose_callback(self, msg: PoseStamped):
        """目标姿态（用于定点观察）"""
        self.target_observation_pose = msg
        self.gimbal_mode = GimbalMode.POINT_OBSERVE

    def track_enable_callback(self, msg: Bool):
        """跟踪使能"""
        self.track_enabled = msg.data
        if msg.data:
            self.gimbal_mode = GimbalMode.TRACKING
        else:
            self.gimbal_mode = GimbalMode.MANUAL

    def start_patrol_mode(self):
        """开始巡检模式"""
        self.gimbal_mode = GimbalMode.PATROL
        self.current_patrol_index = 0
        self.patrol_points = [
            self.presets['level'],
            self.presets['down30'],
            self.presets['down45'],
            self.presets['down60'],
            self.presets['down45'],
            self.presets['down30'],
        ]
        self.get_logger().info('开始巡检模式')

    def stop_patrol_mode(self):
        """停止巡检模式"""
        self.gimbal_mode = GimbalMode.MANUAL
        self.get_logger().info('停止巡检模式')

    def gimbal_control_loop(self):
        """云台控制循环"""
        if self.gimbal_mode == GimbalMode.PATROL:
            self.execute_patrol()
        elif self.gimbal_mode == GimbalMode.POINT_OBSERVE:
            self.execute_point_observe()
        elif self.gimbal_mode == GimbalMode.TRACKING:
            self.execute_tracking()

        # 发送云台控制命令
        self.send_mount_control()

        # 发布当前角度
        self.publish_current_angle()

    def execute_patrol(self):
        """执行巡检"""
        if len(self.patrol_points) == 0:
            return

        target = self.patrol_points[self.current_patrol_index]
        self.target_angle = target

        # 检查是否到达
        dist = math.sqrt(
            (self.current_angle[1] - target[1]) ** 2 +
            (self.current_angle[2] - target[2]) ** 2
        )
        if dist < 2.0:  # 2度误差范围内
            self.current_patrol_index = (self.current_patrol_index + 1) % len(self.patrol_points)

    def execute_point_observe(self):
        """执行定点观察（云台指向目标位置）"""
        if not hasattr(self, 'target_observation_pose'):
            return

        # 根据目标位置计算云台角度
        # 这里简化处理，实际需要根据相机内参和目标3D位置计算
        pass

    def execute_tracking(self):
        """执行跟拍"""
        if self.tracked_target_pose is None:
            return

        # 持续跟踪目标
        pass

    def send_mount_control(self):
        """发送云台控制命令"""
        cmd = MountControl()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'

        # 角度模式下设置俯仰角
        cmd.mode = 2  # MAV_MOUNT_MODE_NEUTRAL or angle mode

        # 设置目标角度
        cmd.pitch = math.radians(self.target_angle[1])
        cmd.yaw = math.radians(self.target_angle[2])

        # 角度控制
        cmd.roll = math.radians(self.target_angle[0])

        self.mount_control_pub.publish(cmd)

    def publish_current_angle(self):
        """发布当前云台角度"""
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'base_link'
        roll, pitch, yaw = map(math.radians, self.current_angle)
        q = self.euler_to_quaternion(roll, pitch, yaw)
        pose.pose.orientation.x = q[0]
        pose.pose.orientation.y = q[1]
        pose.pose.orientation.z = q[2]
        pose.pose.orientation.w = q[3]
        self.gimbal_angle_pub.publish(pose)

    @staticmethod
    def quaternion_to_euler(x, y, z, w):
        """四元数转欧拉角"""
        t0 = 2.0 * (w * x + y * z)
        t1 = 1.0 - 2.0 * (x * x + y * y)
        roll = math.atan2(t0, t1)

        t2 = 2.0 * (w * y - z * x)
        t2 = max(-1.0, min(1.0, t2))
        pitch = math.asin(t2)

        t3 = 2.0 * (w * z + x * y)
        t4 = 1.0 - 2.0 * (y * y + z * z)
        yaw = math.atan2(t3, t4)

        return roll, pitch, yaw

    @staticmethod
    def euler_to_quaternion(roll, pitch, yaw):
        """欧拉角转四元数"""
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        w = cr * cp * cy + sr * sp * sy
        x = sr * cp * cy - cr * sp * sy
        y = cr * sp * cy + sr * cp * sy
        z = cr * cp * sy - sr * sp * cy

        return (x, y, z, w)


def main(args=None):
    rclpy.init(args=args)
    node = GimbalControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()