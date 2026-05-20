#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped

class OdomToPose(Node):
    def __init__(self):
        super().__init__('odom_to_pose')
        self.declare_parameter('odom_topic', '/Odometry')
        self.declare_parameter('pose_topic', '/grid_map/pose')
        self.declare_parameter('frame_id', '')  # 可留空：沿用 odom.header.frame_id

        odom_topic = self.get_parameter('odom_topic').value
        pose_topic = self.get_parameter('pose_topic').value

        self.pub = self.create_publisher(PoseStamped, pose_topic, 10)
        self.sub = self.create_subscription(Odometry, odom_topic, self.cb, 10)

        self.frame_id_override = self.get_parameter('frame_id').value
        self.get_logger().info(f'Bridging {odom_topic} -> {pose_topic}')

    def cb(self, odom: Odometry):
        msg = PoseStamped()
        msg.header.stamp = odom.header.stamp
        msg.header.frame_id = self.frame_id_override if self.frame_id_override else odom.header.frame_id
        msg.pose = odom.pose.pose
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = OdomToPose()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
