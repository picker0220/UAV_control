#!/usr/bin/env python3
import math
from enum import Enum, auto

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Bool, Float64, String
from sensor_msgs.msg import Illuminance


class LightMode(Enum):
    OFF = auto()
    AUTO = auto()
    LOW = auto()
    MEDIUM = auto()
    HIGH = auto()
    STROBE = auto()
    PATROL = auto()


class LightControllerNode(Node):
    def __init__(self):
        super().__init__('light_controller_node')
        self.light_mode = LightMode.AUTO
        self.current_brightness = 0.0
        self.is_light_on = False
        self.AUTO_THRESHOLD_HIGH = 100.0
        self.AUTO_THRESHOLD_LOW = 30.0
        self.BRIGHTNESS_LOW = 0.3
        self.BRIGHTNESS_MEDIUM = 0.6
        self.BRIGHTNESS_HIGH = 1.0
        self.flight_mode = 'unknown'
        self.mission_active = False
        self.emergency_active = False

        self.light_command_pub = self.create_publisher(String, '/mavros/led_control', 10)
        self.brightness_pub = self.create_publisher(Float64, '/control_function/lights/brightness', 10)

        qos_reliable = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
        self.create_subscription(Illuminance, '/oak/ambient/light', self.ambient_light_callback, qos_reliable)
        self.create_subscription(String, '/control_function/flight_state', self.flight_state_callback, qos_reliable)
        self.create_subscription(String, '/control_function/lights/command', self.light_command_callback, qos_reliable)
        self.create_subscription(Bool, '/control_function/mission/active', self.mission_callback, qos_reliable)
        self.create_subscription(Bool, '/control_function/emergency/active', self.emergency_callback, qos_reliable)

        self.create_timer(0.1, self.light_control_loop)
        self.get_logger().info('LightControllerNode started')

    def ambient_light_callback(self, msg: Illuminance):
        self.ambient_light = msg.illuminance
        self.auto_adjust_light()

    def flight_state_callback(self, msg: String):
        self.flight_mode = msg.data

    def light_command_callback(self, msg: String):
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
        self.mission_active = msg.data

    def emergency_callback(self, msg: Bool):
        was_emergency = self.emergency_active
        self.emergency_active = msg.data
        if was_emergency and not self.emergency_active:
            self.current_brightness = self.BRIGHTNESS_MEDIUM
            self.is_light_on = False

    def set_light_mode(self, mode: LightMode):
        self.light_mode = mode
        if mode == LightMode.OFF:
            self.current_brightness = 0.0
            self.is_light_on = False
        elif mode == LightMode.LOW:
            self.current_brightness = self.BRIGHTNESS_LOW
            self.is_light_on = True
        elif mode == LightMode.MEDIUM:
            self.current_brightness = self.BRIGHTNESS_MEDIUM
            self.is_light_on = True
        elif mode == LightMode.HIGH:
            self.current_brightness = self.BRIGHTNESS_HIGH
            self.is_light_on = True
        elif mode == LightMode.STROBE:
            self.is_light_on = True
        elif mode == LightMode.PATROL:
            self.is_light_on = True
        elif mode == LightMode.AUTO:
            self.is_light_on = True
        self.get_logger().info(f'Light mode switched to {mode.name}')

    def auto_adjust_light(self):
        if self.light_mode != LightMode.AUTO or not hasattr(self, 'ambient_light'):
            return
        if self.ambient_light > self.AUTO_THRESHOLD_HIGH:
            self.current_brightness = 0.0
            self.is_light_on = False
        elif self.ambient_light < self.AUTO_THRESHOLD_LOW:
            if self.flight_mode in ['HOVER', 'MISSION', 'TAKEOFF']:
                self.current_brightness = self.BRIGHTNESS_MEDIUM
            else:
                self.current_brightness = self.BRIGHTNESS_LOW
            self.is_light_on = True

    def light_control_loop(self):
        if self.emergency_active:
            self.execute_strobe()
        else:
            if self.mission_active and self.flight_mode == 'MISSION':
                self.current_brightness = self.BRIGHTNESS_HIGH
                self.is_light_on = True
            if self.light_mode == LightMode.PATROL:
                self.execute_patrol_light()
        self.send_light_command()
        msg = Float64(); msg.data = self.current_brightness
        self.brightness_pub.publish(msg)

    def execute_strobe(self):
        self.is_light_on = not self.is_light_on
        self.current_brightness = 1.0 if self.is_light_on else 0.0
        self.get_logger().info(f'Emergency strobe: brightness={self.current_brightness:.2f}')

    def execute_patrol_light(self):
        t = self.get_clock().now().nanoseconds / 1e9
        self.current_brightness = 0.5 + 0.3 * math.sin(t * 2)

    def send_light_command(self):
        cmd = String()
        if self.is_light_on:
            cmd.data = 'strobe' if self.light_mode == LightMode.STROBE else f'on|{self.current_brightness:.2f}'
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
