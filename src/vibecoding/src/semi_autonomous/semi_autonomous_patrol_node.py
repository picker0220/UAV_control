#!/usr/bin/env python3
"""
半自动巡检模块
功能：用户选区域/目标，系统自动完成路径与姿态控制
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped, Point, Quaternion
from nav_msgs.msg import Path
from sensor_msgs.msg import Image, PointCloud2
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Bool, String, Int32
from vibecoding.src.common.core_types import FlightMission
import numpy as np
import math


class InspectionTarget:
    """巡检目标"""

    def __init__(self, id: int, position: tuple, priority: int = 0, inspection_type: str = 'default'):
        self.id = id
        self.position = position  # (x, y, z)
        self.priority = priority  # 0-100
        self.inspection_type = inspection_type
        self.visited = False
        self.inspected_count = 0

    def to_waypoint(self, yaw: float = 0.0) -> tuple:
        return (*self.position, yaw)


class SemiAutonomousPatrolNode(Node):
    """
    半自动巡检节点
    功能：
    1. 接收用户选择的巡检区域/目标
    2. 自动生成巡检路径
    3. 自动控制云台姿态
    4. 支持暂停/继续/跳过
    """

    def __init__(self):
        super().__init__('semi_autonomous_patrol_node')

        # 巡检目标列表
        self.inspection_targets = []
        self.current_target_index = 0

        # 巡检参数
        self.target_height = 5.0  # 巡检目标高度
        self.observation_distance = 3.0  # 观察距离
        self.yaw_offset = 0.0  # 偏航角偏移
        self.min_target_distance = 2.0  # 最小目标间距

        # 状态
        self.is_patrol_active = False
        self.is_paused = False
        self.auto_control_gimbal = True

        # 发布器
        self.waypoints_pub = self.create_publisher(Path, '/vibecoding/patrol/waypoints', 10)
        self.target_marker_pub = self.create_publisher(MarkerArray, '/vibecoding/patrol/targets_marker', 10)
        self.gimbal_target_pub = self.create_publisher(PoseStamped, '/vibecoding/gimbal/target_pose', 10)
        self.mission_cmd_pub = self.create_publisher(String, '/vibecoding/mission_command', 10)
        self.status_pub = self.create_publisher(String, '/vibecoding/patrol/status', 10)

        # 订阅器
        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10)

        self.create_subscription(PoseStamped, '/vibecoding/patrol/add_target', self.add_target_callback, qos_reliable)
        self.create_subscription(Marker, '/vibecoding/patrol/region_select', self.region_select_callback, qos_reliable)
        self.create_subscription(String, '/vibecoding/patrol/command', self.patrol_command_callback, qos_reliable)
        self.create_subscription(Bool, '/vibecoding/patrol/gimbal_auto', self.gimbal_auto_callback, qos_reliable)
        self.create_subscription(PoseStamped, '/Odometry', self.odom_callback, qos_reliable)

        # 定时器
        self.create_timer(0.5, self.patrol_loop)
        self.create_timer(1.0, self.publish_markers)

        self.get_logger().info('SemiAutonomousPatrolNode started')

    def add_target_callback(self, msg: PoseStamped):
        """添加巡检目标"""
        pos = msg.pose.position
        target = InspectionTarget(
            id=len(self.inspection_targets),
            position=(pos.x, pos.y, pos.z),
            priority=50,
            inspection_type='point'
        )
        self.inspection_targets.append(target)
        self.get_logger().info(f'添加巡检目标: ({pos.x:.1f}, {pos.y:.1f}, {pos.z:.1f})')

    def region_select_callback(self, msg: Marker):
        """区域选择（用户在地图上画一个区域）"""
        # 从Marker中提取区域范围
        if msg.type == Marker.CUBE or msg.type == Marker.SPHERE:
            center = msg.pose.position
            scale = msg.scale

            # 在区域内生成多个巡检点
            grid_size = 3  # 3x3网格
            for i in range(grid_size):
                for j in range(grid_size):
                    x = center.x - scale.x / 2 + (i + 0.5) * scale.x / grid_size
                    y = center.y - scale.y / 2 + (j + 0.5) * scale.y / grid_size

                    target = InspectionTarget(
                        id=len(self.inspection_targets),
                        position=(x, y, self.target_height),
                        priority=30,
                        inspection_type='region'
                    )
                    self.inspection_targets.append(target)

            self.get_logger().info(f'区域选择完成，生成 {grid_size * grid_size} 个巡检点')

    def patrol_command_callback(self, msg: String):
        """巡检命令"""
        command = msg.data.lower()
        if command == 'start':
            self.start_patrol()
        elif command == 'stop':
            self.stop_patrol()
        elif command == 'pause':
            self.pause_patrol()
        elif command == 'resume':
            self.resume_patrol()
        elif command == 'skip':
            self.skip_current_target()
        elif command == 'clear':
            self.clear_targets()

    def gimbal_auto_callback(self, msg: Bool):
        """云台自动控制开关"""
        self.auto_control_gimbal = msg.data

    def odom_callback(self, msg: PoseStamped):
        """当前位置回调"""
        self.current_position = msg.pose.position

    def start_patrol(self):
        """开始巡检"""
        if len(self.inspection_targets) == 0:
            self.get_logger().warn('没有巡检目标')
            return

        self.is_patrol_active = True
        self.is_paused = False
        self.current_target_index = 0

        # 生成航点
        waypoints = self.generate_waypoints()

        # 发布航点
        self.publish_waypoints(waypoints)

        # 发送任务开始命令
        cmd = String()
        cmd.data = 'start'
        self.mission_cmd_pub.publish(cmd)

        self.get_logger().info(f'巡检开始，共 {len(waypoints)} 个航点')

    def stop_patrol(self):
        """停止巡检"""
        self.is_patrol_active = False
        self.is_paused = False
        self.get_logger().info('巡检停止')

    def pause_patrol(self):
        """暂停巡检"""
        self.is_paused = True
        cmd = String()
        cmd.data = 'pause'
        self.mission_cmd_pub.publish(cmd)
        self.get_logger().info('巡检暂停')

    def resume_patrol(self):
        """继续巡检"""
        self.is_paused = False
        cmd = String()
        cmd.data = 'resume'
        self.mission_cmd_pub.publish(cmd)
        self.get_logger().info('巡检继续')

    def skip_current_target(self):
        """跳过当前目标"""
        if self.current_target_index < len(self.inspection_targets):
            self.inspection_targets[self.current_target_index].visited = True
            self.current_target_index += 1
            self.get_logger().info(f'跳过目标 {self.current_target_index}')

    def clear_targets(self):
        """清空目标"""
        self.inspection_targets = []
        self.current_target_index = 0
        self.get_logger().info('已清空所有巡检目标')

    def generate_waypoints(self) -> list:
        """生成航点列表"""
        waypoints = []
        for target in self.inspection_targets:
            x, y, z = target.position
            waypoints.append((x, y, z, self.yaw_offset))
        return waypoints

    def publish_waypoints(self, waypoints: list):
        """发布航点"""
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'map'

        for wp in waypoints:
            pose = PoseStamped()
            pose.header.stamp = path.header.stamp
            pose.header.frame_id = 'map'
            pose.pose.position.x = wp[0]
            pose.pose.position.y = wp[1]
            pose.pose.position.z = wp[2]
            waypoints.append(pose)

        self.waypoints_pub.publish(path)

    def patrol_loop(self):
        """巡检主循环"""
        if not self.is_patrol_active or self.is_paused:
            return

        if self.current_target_index >= len(self.inspection_targets):
            self.get_logger().info('所有巡检目标完成')
            self.is_patrol_active = False
            return

        # 自动控制云台指向当前目标
        if self.auto_control_gimbal:
            self.control_gimbal_for_target()

        # 发布状态
        self.publish_status()

    def control_gimbal_for_target(self):
        """控制云台指向当前巡检目标"""
        if self.current_target_index >= len(self.inspection_targets):
            return

        target = self.inspection_targets[self.current_target_index]

        # 计算云台应该指向的位置（目标下方或目标中心）
        gimbal_pose = PoseStamped()
        gimbal_pose.header.stamp = self.get_clock().now().to_msg()
        gimbal_pose.header.frame_id = 'map'

        # 目标位置
        gimbal_pose.pose.position.x = target.position[0]
        gimbal_pose.pose.position.y = target.position[1]
        gimbal_pose.pose.position.z = target.position[2]

        self.gimbal_target_pub.publish(gimbal_pose)

    def publish_markers(self):
        """发布目标标记（用于RViz显示）"""
        marker_array = MarkerArray()

        for i, target in enumerate(self.inspection_targets):
            marker = Marker()
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.header.frame_id = 'map'
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD

            marker.pose.position.x = target.position[0]
            marker.pose.position.y = target.position[1]
            marker.pose.position.z = target.position[2]

            marker.scale.x = 0.5
            marker.scale.y = 0.5
            marker.scale.z = 0.5

            # 已访问的目标标记为绿色，未访问为黄色
            if target.visited:
                marker.color.r = 0.0
                marker.color.g = 1.0
                marker.color.b = 0.0
            elif i == self.current_target_index:
                marker.color.r = 1.0
                marker.color.g = 1.0
                marker.color.b = 0.0
            else:
                marker.color.r = 1.0
                marker.color.g = 0.5
                marker.color.b = 0.0

            marker.color.a = 1.0

            marker_array.markers.append(marker)

        self.target_marker_pub.publish(marker_array)

    def publish_status(self):
        """发布巡检状态"""
        status = String()
        total = len(self.inspection_targets)
        current = self.current_target_index
        status.data = f'patrol|{current}|{total}|{len([t for t in self.inspection_targets if t.visited])}'
        self.status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = SemiAutonomousPatrolNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()