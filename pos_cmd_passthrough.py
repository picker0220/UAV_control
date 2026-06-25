#!/usr/bin/env python3
"""pos_cmd_passthrough.py

临时验证脚本: 把 /planning/pos_cmd 直接转发到 /mavros/setpoint_position/local,
不做坐标系转换, 不做状态机. 只用来验证链路是否通.

用法:
  ros2 launch mavros px4.launch
  ros2 launch ego_planner run_test.launch.py
  # 不要启 flight_control_node
  python3 pos_cmd_passthrough.py
  # 发一个 goal 触发 planner
  ros2 topic pub --once /move_base_simple/goal geometry_msgs/msg/PoseStamped \
    "{header: {frame_id: 'world'}, pose: {position: {x: 2.0, y: 1.0, z: 1.0}, orientation: {w: 1.0}}}"
  # 看输出
  ros2 topic hz /mavros/setpoint_position/local
  ros2 topic echo /mavros/setpoint_position/local
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from quadrotor_msgs.msg import PositionCommand


class PosCmdPassthrough(Node):
    def __init__(self):
        super().__init__('pos_cmd_passthrough')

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
            'PosCmdPassthrough started. /planning/pos_cmd -> /mavros/setpoint_position/local')

    def cmd_cb(self, msg: PositionCommand):
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'map'

        # 直接转发 (不转 NWU->ENU). 注意: flight_control_node 内部会做转换,
        # 你这个临时脚本为了验证链路通不通, 先用 pos_cmd 原始数字.
        pose.pose.position.x = float(msg.position.x)
        pose.pose.position.y = float(msg.position.y)
        pose.pose.position.z = float(msg.position.z)

        cy = math.cos(float(msg.yaw) * 0.5)
        sy = math.sin(float(msg.yaw) * 0.5)
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = sy
        pose.pose.orientation.w = cy

        self.pub.publish(pose)
        self.get_logger().info(
            f'pos=({pose.pose.position.x:.2f},{pose.pose.position.y:.2f},{pose.pose.position.z:.2f})',
            throttle_duration_sec=1.0)


def main():
    rclpy.init()
    rclpy.spin(PosCmdPassthrough())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
