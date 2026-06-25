#!/usr/bin/env python3
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, TwistStamped

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy


class OdomToVisionPoseNode(Node):
    def __init__(self):
        super().__init__('odom_to_vision_pose_node')

        self.declare_parameter('input_topic', '/Odometry')      
        self.declare_parameter('pose_output_topic', '/mavros/vision_pose/pose')
        self.declare_parameter('twist_output_topic', '/mavros/vision_pose/twist')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('child_frame_id', 'base_link')
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('use_latest_stamp', True)

        input_topic = self.get_parameter('input_topic').value
        pose_output_topic = self.get_parameter('pose_output_topic').value
        twist_output_topic = self.get_parameter('twist_output_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.child_frame_id = self.get_parameter('child_frame_id').value
        publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self.use_latest_stamp = bool(self.get_parameter('use_latest_stamp').value)

        self.latest_odom = None

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.sub = self.create_subscription(
            Odometry,
            input_topic,
            self.odom_callback,
            qos,
        )
        self.pose_pub = self.create_publisher(PoseStamped, pose_output_topic, 10)
        self.twist_pub = self.create_publisher(TwistStamped, twist_output_topic, 10)

        if publish_rate_hz <= 0.0:
            self.get_logger().warn(
                f'Invalid publish_rate_hz=(publish_rate_hz), fallback to 20.0')
            publish_rate_hz = 20.0
        period = 1.0 / publish_rate_hz
        self.timer = self.create_timer(period, self.timer_callback)

        self.get_logger().info(
            f'OdomToVisionPoseNode started: {input_topic} -> '
            f'{pose_output_topic} / {twist_output_topic} '
            f'@{publish_rate_hz:1f} Hz, frame_id={self.frame_id}')
        
    def odom_callback(self, msg:Odometry):
        self.latest_odom = msg

    def timer_callback(self):
        if self.latest_odom is None:
            return
        
        if self.use_latest_stamp:
            stamp = self.get_clock().now().to_msg()
        else:
            stamp = self.latest_odom.header.stamp
        
        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = self.frame_id
        pose_msg.pose.position = self.latest_odom.pose.pose.position
        pose_msg.pose.orientation = self.latest_odom.pose.pose.orientation
        self.pose_pub.publish(pose_msg)

        twist_msg = TwistStamped()
        twist_msg.header.stamp = stamp
        twist_msg.header.frame_id = self.frame_id
        twist_msg.twist.linear = self.latest_odom.twist.twist.linear
        twist_msg.twist.angular = self.latest_odom.twist.twist.angular
        self.twist_pub.publish(twist_msg)


def main(args=None):
    rclpy.init(args=args)
    node = OdomToVisionPoseNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
