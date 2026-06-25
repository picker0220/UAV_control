#!/usr/bin/env python3
from collections import deque
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Bool, String
from sensor_msgs.msg import Imu, BatteryState, NavSatFix
from nav_msgs.msg import Odometry
from mavros_msgs.msg import State

from common.core_types import HealthStatus, HealthReport, DegradationStrategy


class SimHealthCheckNode(Node):
    def __init__(self):
        super().__init__('sim_health_check_node')
        self.imu_buffer = deque(maxlen=100)
        self.battery_buffer = deque(maxlen=20)
        self.gps_buffer = deque(maxlen=50)
        self.is_flying = False
        self.IMU_STABLE_THRESHOLD = 1.0
        self.BATTERY_MIN_VOLTAGE = 9.5
        self.BATTERY_MIN_LEVEL = 5.0

        self.health_status_pub = self.create_publisher(String, '/control_function/health_status', 10)
        self.fault_report_pub = self.create_publisher(String, '/control_function/fault_report', 10)
        self.can_takeoff_pub = self.create_publisher(Bool, '/control_function/can_takeoff', 10)

        qos_reliable = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
        qos_sensor = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=10)

        self.create_subscription(Imu, '/livox/imu_rect', self.imu_callback, qos_sensor)
        self.create_subscription(Imu, '/mavros/imu/data_raw', self.imu_callback, qos_reliable)
        self.create_subscription(BatteryState, '/mavros/battery/status', self.battery_callback, qos_reliable)
        self.create_subscription(NavSatFix, '/mavros/global_position/global', self.gps_callback, qos_reliable)
        self.create_subscription(State, '/mavros/state', self.vehicle_status_callback, qos_reliable)
        self.create_subscription(Odometry, '/Odometry', self.odom_callback, qos_reliable)

        self.create_timer(0.5, self.periodic_check)
        self.get_logger().info('SimHealthCheckNode started')

    def imu_callback(self, msg: Imu):
        self.imu_buffer.append({
            'angular_velocity': [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z],
            'timestamp': self.get_clock().now().nanoseconds / 1e9,
        })

    def battery_callback(self, msg: BatteryState):
        self.battery_buffer.append({
            'voltage': msg.voltage,
            'percentage': msg.percentage,
            'current': msg.current,
            'timestamp': self.get_clock().now().nanoseconds / 1e9,
        })

    def gps_callback(self, msg: NavSatFix):
        self.gps_buffer.append({
            'latitude': msg.latitude,
            'longitude': msg.longitude,
            'altitude': msg.altitude,
            'timestamp': self.get_clock().now().nanoseconds / 1e9,
        })

    def vehicle_status_callback(self, msg: State):
        self.vehicle_status = msg

    def odom_callback(self, msg: Odometry):
        self.current_pose = msg.pose.pose

    def preflight_checks(self) -> HealthReport:
        report = HealthReport()
        report.timestamp = self.get_clock().now().nanoseconds / 1e9

        if hasattr(self, 'vehicle_status') and getattr(self.vehicle_status, 'connected', False):
            report.motor_ok = True
        else:
            report.errors.append('Vehicle connection unavailable')

        if len(self.imu_buffer) > 5:
            angular_velocities = np.array([d['angular_velocity'] for d in self.imu_buffer])
            std = np.std(angular_velocities, axis=0)
            report.imu_ok = np.mean(std) < self.IMU_STABLE_THRESHOLD
            if not report.imu_ok:
                report.errors.append('IMU unstable in simulation')
        else:
            report.warnings.append('IMU data still warming up')
            report.imu_ok = True

        if len(self.battery_buffer) > 0:
            latest = self.battery_buffer[-1]
            report.esc_ok = latest['voltage'] >= self.BATTERY_MIN_VOLTAGE
            if latest['percentage'] < self.BATTERY_MIN_LEVEL:
                report.errors.append(f'Sim battery too low: {latest["percentage"]:.1f}%')
            elif not report.esc_ok:
                report.warnings.append(f'Sim battery voltage low: {latest["voltage"]:.2f}V')
        else:
            report.warnings.append('Battery status unavailable in simulation, bypassed')
            report.esc_ok = True

        report.communication_ok = True
        report.storage_ok = True

        if len(report.errors) == 0:
            report.status = HealthStatus.OK if len(report.warnings) == 0 else HealthStatus.WARNING
        else:
            report.status = HealthStatus.ERROR
        return report

    def in_flight_monitor(self) -> DegradationStrategy:
        strategy = DegradationStrategy()
        if len(self.imu_buffer) > 30:
            angular_velocities = np.array([d['angular_velocity'] for d in self.imu_buffer])
            std = np.std(angular_velocities, axis=0)
            max_angular_std = np.max(std)
            if max_angular_std > 2.5:
                strategy.level = 2
                strategy.reason = 'Strong disturbance detected in simulation'
                strategy.max_speed = 2.0
                strategy.position_hold_only = True
            elif max_angular_std > 1.2:
                strategy.level = 1
                strategy.reason = 'Moderate disturbance detected in simulation'
                strategy.max_speed = 3.0
        return strategy

    def periodic_check(self):
        if self.is_flying:
            self.publish_degradation_strategy(self.in_flight_monitor())
        else:
            self.publish_health_report(self.preflight_checks())

    def publish_health_report(self, report: HealthReport):
        error_text = '; '.join(report.errors) if report.errors else 'none'
        warning_text = '; '.join(report.warnings) if report.warnings else 'none'
        status_msg = String()
        status_msg.data = (
            f'status={report.status.name}|mode=SIM|'
            f'motor_ok={report.motor_ok}|esc_ok={report.esc_ok}|imu_ok={report.imu_ok}|'
            f'communication_ok={report.communication_ok}|storage_ok={report.storage_ok}|'
            f'errors={error_text}|warnings={warning_text}'
        )
        self.health_status_pub.publish(status_msg)
        can_takeoff = Bool()
        can_takeoff.data = report.status in [HealthStatus.OK, HealthStatus.WARNING]
        self.can_takeoff_pub.publish(can_takeoff)

    def publish_degradation_strategy(self, strategy: DegradationStrategy):
        if strategy.level > 0:
            fault_msg = String()
            fault_msg.data = f'DEGRADE:{strategy.level}|{strategy.reason}'
            self.fault_report_pub.publish(fault_msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimHealthCheckNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
