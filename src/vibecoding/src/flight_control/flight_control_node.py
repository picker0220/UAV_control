#!/usr/bin/env python3
"""
无人机飞行控制与任务管理模块
功能：支持一键起飞/降落、定点悬停、任务航线飞行、失联返航、低电量返航
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Bool, String
from geometry_msgs.msg import PoseStamped, TwistStamped, Vector3
from nav_msgs.msg import Odometry, Path
from mavros_msgs.msg import State, ExtendedState, HomePosition
from px4_msgs.msg import VehicleStatus, VehicleCommand, TrajectorySetpoint
from vibecoding.src.common.core_types import FlightState, ControlSource, FlightMission
from vibecoding.src.health_check.health_check_node import HealthCheckNode
from typing import Optional
import math


class FlightControlNode(Node):
    """
    飞行控制节点：管理所有飞行状态和任务执行
    """

    def __init__(self):
        super().__init__('flight_control_node')

        # 状态机
        self.flight_state = FlightState.DISARMED
        self.control_source = ControlSource.RC
        self.last_control_time = self.get_clock().now()
        self.last_rc_command_time = None

        # 任务相关
        self.current_mission: Optional[FlightMission] = None
        self.current_waypoint_index = 0
        self.home_position = None

        # 控制阈值
        self.HOVER_ALTITUDE = 3.0  # 悬停高度
        self.RTL_ALTITUDE = 20.0   # 返航高度
        self.LOST_SIGNAL_TIMEOUT = 5.0  # 秒
        self.LOW_BATTERY_THRESHOLD = 20.0  # %

        # 发布器
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, '/px4_msgs/vehicle_command', 10)
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/px4_msgs/trajectory_setpoint', 10)
        self.state_pub = self.create_publisher(
            String, '/vibecoding/flight_state', 10)

        # 订阅器
        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10)

        self.create_subscription(State, '/mavros/state', self.state_callback, qos_reliable)
        self.create_subscription(ExtendedState, '/mavros/extended_state', self.extended_state_callback, qos_reliable)
        self.create_subscription(HomePosition, '/mavros/home_position/home', self.home_position_callback, qos_reliable)
        self.create_subscription(VehicleStatus, '/px4_msgs/vehicle_status', self.vehicle_status_callback, qos_reliable)
        self.create_subscription(Odometry, '/mavros/local_position/odom', self.odom_callback, qos_reliable)
        self.create_subscription(Bool, '/vibecoding/safety_override', self.safety_override_callback, qos_reliable)
        self.create_subscription(String, '/vibecoding/mission_command', self.mission_command_callback, qos_reliable)

        # 定时器
        self.create_timer(0.1, self.control_loop)
        self.create_timer(1.0, self.state_publish_loop)

        self.get_logger().info('FlightControlNode started')

    def state_callback(self, msg: State):
        self.mavros_state = msg

    def extended_state_callback(self, msg: ExtendedState):
        self.extended_state = msg

    def home_position_callback(self, msg: HomePosition):
        self.home_position = msg

    def vehicle_status_callback(self, msg: VehicleStatus):
        self.vehicle_status = msg

    def odom_callback(self, msg: Odometry):
        self.current_odom = msg

    def safety_override_callback(self, msg: Bool):
        if msg.data:
            self.trigger_emergency_stop()

    def mission_command_callback(self, msg: String):
        """处理任务命令"""
        command = msg.data.lower()
        if command == 'takeoff':
            self.request_takeoff()
        elif command == 'land':
            self.request_land()
        elif command == 'rtl':
            self.request_return_home()
        elif command == 'hover':
            self.request_hover()
        elif command == 'pause':
            self.pause_mission()
        elif command == 'resume':
            self.resume_mission()

    # ==================== 一键起飞 ====================

    def request_takeoff(self, target_altitude: float = None):
        """请求起飞"""
        # 检查健康状态
        health_node = HealthCheckNode()
        report = health_node.preflight_checks()
        if report.status.value >= 2:  # ERROR or CRITICAL
            self.get_logger().error(f'起飞检查未通过: {report.errors}')
            return False

        if target_altitude is None:
            target_altitude = self.HOVER_ALTITUDE

        # 发送解锁命令
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_TAKEOFF, target_altitude)
        self.flight_state = FlightState.TAKEOFF
        self.get_logger().info(f'起飞请求已发送，目标高度: {target_altitude}m')
        return True

    def publish_vehicle_command(self, command: int, param1: float = 0, param2: float = 0, param7: float = 0):
        """发送飞控命令"""
        cmd = VehicleCommand()
        cmd.timestamp = self.get_clock().now().nanoseconds // 1000
        cmd.command = command
        cmd.param1 = param1
        cmd.param2 = param2
        cmd.param7 = param7
        self.vehicle_command_pub.publish(cmd)

    # ==================== 一键降落 ====================

    def request_land(self):
        """请求降落"""
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.flight_state = FlightState.LANDING
        self.get_logger().info('降落请求已发送')

    # ==================== 定点悬停 ====================

    def request_hover(self):
        """请求定点悬停"""
        if self.current_odom is None:
            self.get_logger().warn('无法获取当前位置')
            return

        hover_pose = PoseStamped()
        hover_pose.header.stamp = self.get_clock().now().to_msg()
        hover_pose.header.frame_id = 'map'
        hover_pose.pose = self.current_odom.pose.pose

        # 发送位置目标
        self.publish_position_setpoint(
            hover_pose.pose.position.x,
            hover_pose.pose.position.y,
            hover_pose.pose.position.z,
            0.0  # yaw
        )
        self.flight_state = FlightState.HOVER
        self.get_logger().info('悬停请求已发送')

    def publish_position_setpoint(self, x: float, y: float, z: float, yaw: float = 0.0):
        """发送位置设定点"""
        setpoint = TrajectorySetpoint()
        setpoint.timestamp = self.get_clock().now().nanoseconds // 1000
        setpoint.position = [x, y, z]
        setpoint.yaw = yaw
        self.setpoint_pub.publish(setpoint)

    # ==================== 任务航线飞行 ====================

    def load_mission(self, waypoints: list):
        """加载任务航线"""
        self.current_mission = FlightMission(
            waypoints=waypoints,
            return_home_altitude=self.RTL_ALTITUDE
        )
        self.current_waypoint_index = 0
        self.flight_state = FlightState.MISSION
        self.get_logger().info(f'任务已加载，共 {len(waypoints)} 个航点')

    def execute_mission(self):
        """执行当前任务"""
        if self.current_mission is None:
            return

        if self.current_waypoint_index >= len(self.current_mission.waypoints):
            # 任务完成，返回home
            self.request_return_home()
            return

        waypoint = self.current_mission.waypoints[self.current_waypoint_index]
        x, y, z, yaw = waypoint

        self.publish_position_setpoint(x, y, z, yaw)

        # 检查是否接近当前航点
        if self.current_odom is not None:
            dist = math.sqrt(
                (self.current_odom.pose.pose.position.x - x) ** 2 +
                (self.current_odom.pose.pose.position.y - y) ** 2 +
                (self.current_odom.pose.pose.position.z - z) ** 2
            )
            if dist < 1.0:  # 1m范围内认为到达
                self.current_waypoint_index += 1

    def pause_mission(self):
        """暂停任务"""
        self.flight_state = FlightState.HOVER
        self.get_logger().info('任务已暂停')

    def resume_mission(self):
        """继续任务"""
        if self.flight_state == FlightState.HOVER:
            self.flight_state = FlightState.MISSION
            self.get_logger().info('任务已继续')

    # ==================== 失联返航 ====================

    def check_lost_signal(self):
        """检查失联并触发返航"""
        now = self.get_clock().now()
        if self.last_control_time is None:
            return False

        elapsed = (now - self.last_control_time).nanoseconds / 1e9
        if elapsed > self.LOST_SIGNAL_TIMEOUT:
            return True
        return False

    def request_return_home(self):
        """请求返航"""
        if self.home_position is None:
            self.get_logger().warn('未设置home位置，使用当前位置')
            if self.current_odom is not None:
                self.home_position = self.current_odom.pose.pose.position

        self.flight_state = FlightState.RETURN_HOME
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH)
        self.get_logger().info('返航请求已发送')

    # ==================== 低电量返航 ====================

    def check_low_battery(self) -> bool:
        """检查低电量"""
        # 通过mavros获取电池状态
        if hasattr(self, 'vehicle_status'):
            battery_remaining = self.vehicle_status.battery_remaining
            if battery_remaining < self.LOW_BATTERY_THRESHOLD:
                return True
        return False

    # ==================== 紧急停机 ====================

    def trigger_emergency_stop(self):
        """触发紧急停机"""
        self.flight_state = FlightState.EMERGENCY
        # 发送紧急停机命令
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
        self.get_logger().warn('紧急停机已触发')

    # ==================== 控制循环 ====================

    def control_loop(self):
        """主控制循环"""
        now = self.get_clock().now()

        # 检查失联
        if self.check_lost_signal() and self.flight_state not in [FlightState.RETURN_HOME, FlightState.LANDING, FlightState.EMERGENCY]:
            self.get_logger().warn('控制信号失联，触发返航')
            self.request_return_home()

        # 检查低电量
        if self.check_low_battery() and self.flight_state not in [FlightState.RETURN_HOME, FlightState.LANDING]:
            self.get_logger().warn('电池电量过低，触发返航')
            self.request_return_home()

        # 执行任务
        if self.flight_state == FlightState.MISSION:
            self.execute_mission()

        # 更新控制时间
        self.last_control_time = now

    def state_publish_loop(self):
        """状态发布循环"""
        state_msg = String()
        state_msg.data = f'{self.flight_state.name}|{self.control_source.name}'
        self.state_pub.publish(state_msg)


def main(args=None):
    rclpy.init(args=args)
    node = FlightControlNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()