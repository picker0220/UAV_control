#!/usr/bin/env python3
"""
灯光控制模块
功能：自动补光、低照度增强、按任务/模式联动开关
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Bool, Float64, String, Int32
from sensor_msgs.msg import Illuminance
from geometry_msgs.msg import PoseStamped
from enum import Enum, auto


class LightMode(Enum):
    """灯光模式"""
    OFF = auto()           # 关闭
    AUTO = auto()          # 自动（根据环境光）
    LOW = auto()           # 低亮度
    MEDIUM = auto()        # 中等亮度
    HIGH = auto()          # 高亮度
    STROBE = auto()        # 闪烁（警示）
    PATROL = auto()        # 巡检模式


class LightControllerNode(Node):
    """
    灯光控制节点
    """

    def __init__(self):
        super().__init__('light_controller_node')

        # 灯光状态
        self.light_mode = LightMode.AUTO
        self.current_brightness = 0.0  # 0.0 - 1.0
        self.is_light_on = False

        # 环境光阈值
        self.AUTO_THRESHOLD_HIGH = 100.0  # lux, 高于此值关闭补光
        self.AUTO_THRESHOLD_LOW = 30.0   # lux, 低于此值开启补光
        self.BRIGHTNESS_LOW = 0.3
        self.BRIGHTNESS_MEDIUM = 0.6
        self.BRIGHTNESS_HIGH = 1.0

        # 任务联动状态
        self.flight_mode = 'unknown'
        self.mission_active = False
        self.emergency_active = False

        # 发布器
        self.light_command_pub = self.create_publisher(String, '/mavros/led_control', 10)
        self.brightness_pub = self.create_publisher(Float64, '/vibecoding/lights/brightness', 10)

        # 订阅器
        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10)

        self.create_subscription(Illuminance, '/oak/ambient/light', self.ambient_light_callback, qos_reliable)
        self.create_subscription(String, '/vibecoding/flight_state', self.flight_state_callback, qos_reliable)
        self.create_subscription(String, '/vibecoding/lights/command', self.light_command_callback, qos_reliable)
        self.create_subscription(Bool, '/vibecoding/mission/active', self.mission_callback, qos_reliable)
        self.create_subscription(Bool, '/vibecoding/emergency/active', self.emergency_callback, qos_reliable)

        # 定时控制
        self.create_timer(0.1, self.light_control_loop)

        self.get_logger().info('LightControllerNode started')

    def ambient_light_callback(self, msg: Illuminance):
        """环境光回调"""
        self.ambient_light = msg.illuminance
        self.auto_adjust_light()

    def flight_state_callback(self, msg: String):
        """飞行状态回调"""
        self.flight_mode = msg.data

    def light_command_callback(self, msg: String):
        """灯光命令回调"""
        command = msg.data.lower()
        if command == 'off':
            self.set_light_mode(LightMode.OFF)
        elif command == 'low':
            self.set_light_mode(LightMode.LOW)
        elif command == 'medium':
            self.set_light_mode(LightMode.MEDIUM)
        elif command == 'high':
            self.set_light_mode(LightMode.HIGH)
        elif command == 'strobe':
            self.set_light_mode(LightMode.STROBE)
        elif command == 'patrol':
            self.set_light_mode(LightMode.PATROL)
        elif command == 'auto':
            self.set_light_mode(LightMode.AUTO)

    def mission_callback(self, msg: Bool):
        """任务状态回调"""
        self.mission_active = msg.data

    def emergency_callback(self, msg: Bool):
        """紧急状态回调"""
        self.emergency_active = msg.data

    def set_light_mode(self, mode: LightMode):
        """设置灯光模式"""
        self.light_mode = mode
        self.get_logger().info(f'灯光模式切换: {mode.name}')

    def auto_adjust_light(self):
        """根据环境光自动调整"""
        if self.light_mode != LightMode.AUTO:
            return

        if not hasattr(self, 'ambient_light'):
            return

        if self.ambient_light > self.AUTO_THRESHOLD_HIGH:
            # 环境光亮，关闭补光
            self.current_brightness = 0.0
            self.is_light_on = False
        elif self.ambient_light < self.AUTO_THRESHOLD_LOW:
            # 环境光暗，开启补光
            if self.flight_mode in ['HOVER', 'MISSION', 'TAKEOFF']:
                self.current_brightness = self.BRIGHTNESS_MEDIUM
                self.is_light_on = True
            else:
                self.current_brightness = self.BRIGHTNESS_LOW
                self.is_light_on = True

    def light_control_loop(self):
        """灯光控制循环"""
        # 紧急状态下闪烁警示灯
        if self.emergency_active:
            self.execute_strobe()
            return

        # 任务模式下高亮度照明
        if self.mission_active and self.flight_mode == 'MISSION':
            self.current_brightness = self.BRIGHTNESS_HIGH
            self.is_light_on = True

        # 巡检模式
        if self.light_mode == LightMode.PATROL:
            self.execute_patrol_light()

        # 发送灯光命令
        self.send_light_command()

        # 发布亮度状态
        brightness_msg = Float64()
        brightness_msg.data = self.current_brightness
        self.brightness_pub.publish(brightness_msg)

    def execute_strobe(self):
        """执行闪烁模式"""
        import time
        # 快速闪烁
        self.is_light_on = not self.is_light_on
        self.current_brightness = 1.0 if self.is_light_on else 0.0

    def execute_patrol_light(self):
        """执行巡检灯光模式"""
        # 巡检时周期性调整亮度用于跟拍补光
        import math
        t = self.get_clock().now().nanoseconds / 1e9
        self.current_brightness = 0.5 + 0.3 * math.sin(t * 2)  # 周期性变化

    def send_light_command(self):
        """发送灯光控制命令"""
        cmd = String()
        if self.is_light_on:
            if self.light_mode == LightMode.STROBE:
                cmd.data = 'strobe'
            else:
                cmd.data = f'on|{self.current_brightness:.2f}'
        else:
            cmd.data = 'off'
        self.light_command_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = LightControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()