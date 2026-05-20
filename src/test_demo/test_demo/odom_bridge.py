#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
import math

class OdomToPX4Node(Node):
    def __init__(self):
        super().__init__('odom_to_px4_node')
        
        # 参数声明
        self.declare_parameter('input_topic', '/Odometry_calibrated')
        self.declare_parameter('output_topic', '/mavros/vision_pose/pose') 
        self.declare_parameter('use_pose_topic', True)  
        
        input_topic = self.get_parameter('input_topic').get_parameter_value().string_value
        output_topic = self.get_parameter('output_topic').get_parameter_value().string_value
        use_pose = self.get_parameter('use_pose_topic').get_parameter_value().bool_value
        
        # --- 修复 1: 分离 QoS 配置 ---
        
        # 订阅 QoS: 保持 BEST_EFFORT，因为 FAST-LIO 发出的通常是传感器数据(Best Effort)
        qos_sub = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # 发布 QoS: 改为 RELIABLE (或者 SYSTEM_DEFAULT)
        # 这样无论 MAVROS 想要什么，它都能收到 (Reliable 发送者兼容性最强)
        qos_pub = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE, 
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # 根据参数选择发布器类型
        if use_pose:
            self.publisher_ = self.create_publisher(
                PoseStamped, 
                output_topic, 
                qos_pub  # 使用 Reliable
            )
            self.publish_func = self.publish_pose
            self.get_logger().info(f'MODE: PoseStamped -> {output_topic} (Reliable)')
        else:
            self.publisher_ = self.create_publisher(
                Odometry, 
                output_topic, 
                qos_pub  # 使用 Reliable
            )
            self.publish_func = self.publish_odom
            self.get_logger().info(f'MODE: Odometry -> {output_topic} (Reliable)')
        
        # 订阅Fast-LIO2输出
        self.subscription = self.create_subscription(
            Odometry,
            input_topic,
            self.listener_callback,
            qos_sub # 保持 Best Effort 以匹配 Fast-LIO
        )
        
        self.get_logger().info(f'Bridge Subscribed to: {input_topic}')
        self.msg_count = 0
        
    def listener_callback(self, msg):
        self.msg_count += 1
        self.publish_func(msg)
        
        # 调试打印 (每 50 次)
        if self.msg_count % 50 == 0:
            self.get_logger().info(
                f'Callback Triggered #{self.msg_count} | Input Frame: {msg.header.frame_id}'
            )
    
    def publish_pose(self, odom_msg):
        """发布PoseStamped消息"""
        pose_msg = PoseStamped()
        
        # 重写时间戳
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = "map" 
        
        pose_msg.pose = odom_msg.pose.pose
        
        # --- 修复 2: 增加无效数据的调试信息 ---
        if self.is_valid_pose(pose_msg):
            self.publisher_.publish(pose_msg)
        else:
            # 如果数据无效，打印警告（防止静默失败）
            if self.msg_count % 50 == 0: 
                self.get_logger().warn(f'Dropped Invalid Pose! Check NaNs in input.')

    def publish_odom(self, odom_msg):
        """发布Odometry消息"""
        odom_msg.header.stamp = self.get_clock().now().to_msg()
        odom_msg.header.frame_id = "odom"
        odom_msg.child_frame_id = "base_link"
        
        odom_msg.pose.covariance = self.fix_covariance(odom_msg.pose.covariance)
        odom_msg.twist.covariance = self.fix_covariance(odom_msg.twist.covariance)
        
        if self.is_valid_odom(odom_msg):
            self.publisher_.publish(odom_msg)
        else:
             if self.msg_count % 50 == 0:
                self.get_logger().warn(f'Dropped Invalid Odom! Check NaNs in input.')

    def fix_covariance(self, covariance):
        clean_cov = list(covariance)
        for i in range(36):
            if math.isnan(clean_cov[i]) or math.isinf(clean_cov[i]):
                clean_cov[i] = 0.01 if i % 7 == 0 else 0.0
            elif clean_cov[i] == 0.0 and i % 7 == 0:
                clean_cov[i] = 0.01
        return clean_cov
    
    def is_valid_pose(self, pose_msg):
        pos = pose_msg.pose.position
        ori = pose_msg.pose.orientation
        if any(math.isnan(x) or math.isinf(x) for x in [pos.x, pos.y, pos.z, ori.x, ori.y, ori.z, ori.w]):
            return False
        return True
    
    def is_valid_odom(self, odom_msg):
        pos = odom_msg.pose.pose.position
        ori = odom_msg.pose.pose.orientation
        if any(math.isnan(x) or math.isinf(x) for x in [pos.x, pos.y, pos.z, ori.x, ori.y, ori.z, ori.w]):
            return False
        return True

def main(args=None):
    rclpy.init(args=args)
    node = OdomToPX4Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()