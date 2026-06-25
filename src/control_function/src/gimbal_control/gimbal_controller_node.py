#!/usr/bin/env python3
import math
from enum import Enum, auto

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import MountControl
from std_msgs.msg import Float64, Bool, String


class GimbalMode(Enum):
    MANUAL = auto()
    AUTO_FOLLOW = auto()
    PATROL = auto()
    POINT_OBSERVE = auto()
    TRACKING = auto()


class GimbalControllerNode(Node):
    def __init__(self):
        super().__init__('gimbal_controller_node')
        self.gimbal_mode = GimbalMode.MANUAL
        self.current_angle = (0.0, 0.0, 0.0)
        self.target_angle = (0.0, 0.0, 0.0)
        self.is_stabilized = True
        self.presets = {
            'level': (0.0, 0.0, 0.0),
            'down30': (0.0, -30.0, 0.0),
            'down45': (0.0, -45.0, 0.0),
            'down60': (0.0, -60.0, 0.0),
            'front30': (0.0, 30.0, 0.0),
        }
        self.patrol_speed = 30.0
        self.current_patrol_index = 0
        self.patrol_points = []
        self.tracked_target_pose = None
        self.track_enabled = False

        self.mount_control_pub = self.create_publisher(MountControl, '/mavros/mount_control/mount_cmd', 10)
        self.gimbal_angle_pub = self.create_publisher(PoseStamped, '/control_function/gimbal/angle', 10)
        self.camera_mode_pub = self.create_publisher(String, '/control_function/camera/mode', 10)

        qos_reliable = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
        self.create_subscription(PoseStamped, '/mavros/mount_control/orientation', self.gimbal_feedback_callback, qos_reliable)
        self.create_subscription(Float64, '/control_function/gimbal/pitch_command', self.pitch_command_callback, qos_reliable)
        self.create_subscription(String, '/control_function/gimbal/preset_command', self.preset_command_callback, qos_reliable)
        self.create_subscription(PoseStamped, '/control_function/gimbal/target_pose', self.target_pose_callback, qos_reliable)
        self.create_subscription(Bool, '/control_function/gimbal/track_enable', self.track_enable_callback, qos_reliable)

        self.create_timer(0.05, self.gimbal_control_loop)
        self.get_logger().info('GimbalControllerNode started')

    def gimbal_feedback_callback(self, msg: PoseStamped):
        q = msg.pose.orientation
        roll, pitch, yaw = self.quaternion_to_euler(q.x, q.y, q.z, q.w)
        self.current_angle = (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))

    def pitch_command_callback(self, msg: Float64):
        target_pitch = math.degrees(msg.data)
        self.target_angle = (self.target_angle[0], target_pitch, self.target_angle[2])
        self.gimbal_mode = GimbalMode.MANUAL

    def preset_command_callback(self, msg: String):
        preset_name = msg.data.lower()
        if preset_name in self.presets:
            self.target_angle = self.presets[preset_name]
            self.get_logger().info(f'Switched to preset {preset_name}')
        elif preset_name == 'patrol_start':
            self.start_patrol_mode()
        elif preset_name == 'patrol_stop':
            self.stop_patrol_mode()
        elif preset_name == 'follow_start':
            self.gimbal_mode = GimbalMode.AUTO_FOLLOW
        elif preset_name == 'follow_stop':
            self.gimbal_mode = GimbalMode.MANUAL

    def target_pose_callback(self, msg: PoseStamped):
        self.target_observation_pose = msg
        self.gimbal_mode = GimbalMode.POINT_OBSERVE

    def track_enable_callback(self, msg: Bool):
        self.track_enabled = msg.data
        self.gimbal_mode = GimbalMode.TRACKING if msg.data else GimbalMode.MANUAL

    def start_patrol_mode(self):
        self.gimbal_mode = GimbalMode.PATROL
        self.current_patrol_index = 0
        self.patrol_points = [self.presets['level'], self.presets['down30'], self.presets['down45'], self.presets['down60'], self.presets['down45'], self.presets['down30']]
        self.get_logger().info('Started gimbal patrol mode')

    def stop_patrol_mode(self):
        self.gimbal_mode = GimbalMode.MANUAL
        self.get_logger().info('Stopped gimbal patrol mode')

    def gimbal_control_loop(self):
        if self.gimbal_mode == GimbalMode.PATROL:
            self.execute_patrol()
        elif self.gimbal_mode == GimbalMode.POINT_OBSERVE:
            self.execute_point_observe()
        elif self.gimbal_mode == GimbalMode.TRACKING:
            self.execute_tracking()
        self.send_mount_control()
        self.publish_current_angle()

    def execute_patrol(self):
        if not self.patrol_points:
            return
        target = self.patrol_points[self.current_patrol_index]
        self.target_angle = target
        dist = math.sqrt((self.current_angle[1] - target[1]) ** 2 + (self.current_angle[2] - target[2]) ** 2)
        if dist < 2.0:
            self.current_patrol_index = (self.current_patrol_index + 1) % len(self.patrol_points)

    def execute_point_observe(self):
        if not hasattr(self, 'target_observation_pose'):
            return

    def execute_tracking(self):
        if self.tracked_target_pose is None:
            return

    def send_mount_control(self):
        cmd = MountControl()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'
        cmd.mode = 2
        cmd.pitch = math.radians(self.target_angle[1])
        cmd.yaw = math.radians(self.target_angle[2])
        cmd.roll = math.radians(self.target_angle[0])
        self.mount_control_pub.publish(cmd)

    def publish_current_angle(self):
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'base_link'
        roll, pitch, yaw = map(math.radians, self.current_angle)
        q = self.euler_to_quaternion(roll, pitch, yaw)
        pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = q
        self.gimbal_angle_pub.publish(pose)

    @staticmethod
    def quaternion_to_euler(x, y, z, w):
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
        return x, y, z, w


def main(args=None):
    rclpy.init(args=args)
    node = GimbalControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
