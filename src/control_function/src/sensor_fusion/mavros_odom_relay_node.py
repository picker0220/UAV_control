#!/usr/bin/env python3

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy


class MavrosOdomRelayNode(Node):
    def __init__(self):
        super().__init__('mavros_odom_relay_node')

        self.input_topic = self.declare_parameter(
            'input_topic', '/mavros/local_position/odom').value
        self.output_topic = self.declare_parameter(
            'output_topic', '/Odometry').value
        self.override_frame_id = self.declare_parameter(
            'frame_id', '').value
        self.override_child_frame_id = self.declare_parameter(
            'child_frame_id', '').value

        qos_best_effort = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10)

        self.pub = self.create_publisher(Odometry, self.output_topic, 10)
        self.sub = self.create_subscription(
            Odometry, self.input_topic, self.odom_callback, qos_best_effort)

        self.get_logger().info(
            f'MAVROS odom relay started: {self.input_topic} -> {self.output_topic}')

    def odom_callback(self, msg: Odometry):
        out = Odometry()
        out.header = msg.header
        out.child_frame_id = msg.child_frame_id
        out.pose = msg.pose
        out.twist = msg.twist

        if self.override_frame_id:
            out.header.frame_id = self.override_frame_id
        if self.override_child_frame_id:
            out.child_frame_id = self.override_child_frame_id

        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = MavrosOdomRelayNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
