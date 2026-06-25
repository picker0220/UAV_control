#!/usr/bin/env python3
"""planner_follow_emulator.py

模拟 flight_control_node 的 PLANNER_FOLLOW 行为:
- 订阅 /planning/pos_cmd (NWU)
- 做 NWU->ENU 转换 (跟 flight_control_node L898-900 一样的逻辑)
- 发到 /mavros/setpoint_position/local (ENU)

用于验证: 坐标系转换 + setpoint 链路在 flight_control_node 之外是否正确.
跟 flight_control_node 区别: 跳过状态机/PLANNER_CMD_TIMEOUT/active_setpoint,
直接每次回调就发 setpoint.

用法:
  ros2 launch mavros px4.launch
  ros2 launch ego_planner run_test.launch.py
  # 不要启 flight_control_node
  python3 planner_follow_emulator.py
  ros2 topic pub --once /move_base_simple/goal geometry_msgs/msg/PoseStamped \
    "{header: {frame_id: 'world'}, pose: {position: {x: 2.0, y: 1.0, z: 1.0}, orientation: {w: 1.0}}}"
  ros2 topic hz /mavros/setpoint_position/local
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from quadrotor_msgs.msg import PositionCommand


class PlannerFollowEmulator(Node):
    def __init__(self):
        super().__init__('planner_follow_emulator')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.sub = self.create_subscription(
            PositionCommand, '/planning/pos_cmd', self.cmd_cb, qos)
        self.pub = self.create_publisher(
            PoseStamped, '/mavros/setpoint_position/local', 20)

        self.get_logger().info(
            'PlannerFollowEmulator started (mimics flight_control_node PLANNER_FOLLOW)')

    def cmd_cb(self, msg: PositionCommand):
        # 跟 flight_control_node._set_active_setpoint_from_planner_cmd 一样的转换
        x = float(msg.position.x)
        y = float(msg.position.y)
        z = float(msg.position.z)
        yaw = float(msg.yaw)

        source_frame = (msg.header.frame_id or "").strip()
        if source_frame in ("camera_init", "world"):
            # NWU -> ENU
            nwu_x, nwu_y, nwu_z = x, y, z
            x = -nwu_y
            y = nwu_x
            z = nwu_z
            yaw = yaw - math.pi / 2.0
            yaw = math.atan2(math.sin(yaw), math.cos(yaw))

        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'map'
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = sy
        pose.pose.orientation.w = cy

        self.pub.publish(pose)
        self.get_logger().info(
            f'nwu=({msg.position.x:.2f},{msg.position.y:.2f},{msg.position.z:.2f}) -> '
            f'enu=({x:.2f},{y:.2f},{z:.2f})',
            throttle_duration_sec=1.0)


def main():
    rclpy.init()
    rclpy.spin(PlannerFollowEmulator())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
