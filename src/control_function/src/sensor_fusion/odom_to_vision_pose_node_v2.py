#!/usr/bin/env python3
"""odom_to_vision_pose_node_v2

重写 odom_to_vision_pose_node：
- 改用 input-triggered publish，去掉 20Hz 定时器（避免 Fast-LIO 短时断流时
  MAVROS 看到“假连续”老位姿）。
- 订阅 QOS 改为 RELIABLE 以匹配 Fast-LIO 实际发出的 RELIABLE。
- stamp 默认透传 Fast-LIO.header.stamp（删 use_latest_stamp 参数）。
- pose / twist 都做 NaN/Inf 检查，任意 NaN 直接 drop 并节流 warn。
- 新增 1Hz watchdog：如果 1s 内没收到上游则节流 warn，提示上游断流。

相对原版 odometry_to_vision_pose_node.py 的差异在文件末尾的 "=== v2 CHANGES ==="
列表里有详细逐项说明。
"""

from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, TwistStamped

import math
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy


class OdomToVisionPoseNodeV2(Node):
    def __init__(self):
        super().__init__('odom_to_vision_pose_node_v2')

        # ---- Parameters ----
        self.declare_parameter('input_topic', '/Odometry')
        self.declare_parameter('pose_output_topic', '/mavros/vision_pose/pose')
        self.declare_parameter('twist_output_topic', '/mavros/vision_pose/twist')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('child_frame_id', 'base_link')
        # watchdog: 超过这么久没收到 /Odometry 就节流告警
        self.declare_parameter('watchdog_timeout_sec', 1.0)
        # (no covariance; v2 uses PoseStamped/TwistStamped)

        input_topic = self.get_parameter('input_topic').value
        pose_output_topic = self.get_parameter('pose_output_topic').value
        twist_output_topic = self.get_parameter('twist_output_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.child_frame_id = self.get_parameter('child_frame_id').value
        self.watchdog_timeout_sec = float(self.get_parameter('watchdog_timeout_sec').value)

        # ---- 订阅 RELIABLE 以匹配 Fast-LIO 默认 QOS ----
        # Fast-LIO 的 /Odometry 用 rclcpp 默认 QOS（RELIABLE）。原版用 BEST_EFFORT 也能收，
        # 但理由是反的；这里直接 RELIABLE。
        qos_sub = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # ---- 发布 RELIABLE；MAVROS 端 vision_pose 订阅是 RELIABLE，匹配 ----
        qos_pub = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.sub = self.create_subscription(
            Odometry, input_topic, self.odom_callback, qos_sub,
        )
        self.pose_pub = self.create_publisher(PoseStamped, pose_output_topic, qos_pub)
        self.twist_pub = self.create_publisher(TwistStamped, twist_output_topic, qos_pub)

        # ---- Watchdog state ----
        self.last_recv_time = None
        self.msg_count = 0
        self.dropped_count = 0
        # 1Hz watchdog timer，仅打印“距今多久没收到 /Odometry”
        self._watchdog_timer = self.create_timer(1.0, self._watchdog_tick)

        self.get_logger().info(
            f'OdomToVisionPoseNodeV2 started: {input_topic} -> '
            f'{pose_output_topic} / {twist_output_topic}, '
            f'frame_id={self.frame_id}, watchdog={self.watchdog_timeout_sec}s'
        )

    # ------------------------------------------------------------------
    # Core: event-driven publish. 收到一帧 /Odometry 就 publish 一帧 vision_pose。
    # Fast-LIO 断流则 MAVROS 立即看到 vision_pose 断流，符合预期。
    # ------------------------------------------------------------------
    def odom_callback(self, msg: Odometry):
        self.last_recv_time = self.get_clock().now()
        self.msg_count += 1

        if not self._is_finite_pose(msg.pose.pose):
            self.dropped_count += 1
            self.get_logger().warn_throttle(
                2.0,
                f'Dropped msg #{self.msg_count}: pose has NaN/Inf '
                f'(pos=({msg.pose.pose.position.x:.3f},{msg.pose.pose.position.y:.3f},{msg.pose.pose.position.z:.3f}), '
                f'ori=({msg.pose.pose.orientation.x:.3f},{msg.pose.pose.orientation.y:.3f},'
                f'{msg.pose.pose.orientation.z:.3f},{msg.pose.pose.orientation.w:.3f}))',
            )
            return
        if not self._is_finite_twist(msg.twist.twist):
            self.dropped_count += 1
            self.get_logger().warn_throttle(
                2.0,
                f'Dropped msg #{self.msg_count}: twist has NaN/Inf '
                f'(lin=({msg.twist.twist.linear.x:.3f},{msg.twist.twist.linear.y:.3f},{msg.twist.twist.linear.z:.3f}), '
                f'ang=({msg.twist.twist.angular.x:.3f},{msg.twist.twist.angular.y:.3f},{msg.twist.twist.angular.z:.3f}))',
            )
            return

        # stamp 透传 Fast-LIO.header.stamp，不再用 get_clock().now()。
        stamp = msg.header.stamp

        # pose
        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = self.frame_id
        pose_msg.pose.position = msg.pose.pose.position
        pose_msg.pose.orientation = msg.pose.pose.orientation

        # twist
        twist_msg = TwistStamped()
        twist_msg.header.stamp = stamp
        twist_msg.header.frame_id = self.frame_id
        twist_msg.twist.linear = msg.twist.twist.linear
        twist_msg.twist.angular = msg.twist.twist.angular

        self.pose_pub.publish(pose_msg)
        self.twist_pub.publish(twist_msg)

    # ------------------------------------------------------------------
    # Watchdog: 1Hz 打印上游断流时长。> watchdog_timeout_sec 节流 warn。
    # ------------------------------------------------------------------
    def _watchdog_tick(self):
        if self.last_recv_time is None:
            return
        age = (self.get_clock().now() - self.last_recv_time).nanoseconds / 1e9
        if age > self.watchdog_timeout_sec:
            self.get_logger().warn_throttle(
                2.0,
                f'/Odometry stale by {age:.2f}s '
                f'(> {self.watchdog_timeout_sec}s threshold). '
                f'vision_pose publishing paused. '
                f'received={self.msg_count}, dropped={self.dropped_count}',
            )

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------
    @staticmethod
    def _is_finite_pose(pose) -> bool:
        for v in (pose.position.x, pose.position.y, pose.position.z,
                  pose.orientation.x, pose.orientation.y,
                  pose.orientation.z, pose.orientation.w):
            if not math.isfinite(v):
                return False
        return True

    @staticmethod
    def _is_finite_twist(twist) -> bool:
        for v in (twist.linear.x, twist.linear.y, twist.linear.z,
                  twist.angular.x, twist.angular.y, twist.angular.z):
            if not math.isfinite(v):
                return False
        return True

def main(args=None):
    rclpy.init(args=args)
    node = OdomToVisionPoseNodeV2()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


# === v2 CHANGES ===  (相对 src/control_function/src/sensor_fusion/odom_to_vision_pose_node.py)
#
# 1. Publish 模式: 删掉 20Hz 定时器 (timer_callback)，改为 odom_callback 里直接 publish。
#    原版的 1.0/0.05 定时器会在 Fast-LIO 短时断流时持续重发 self.latest_odom，
#    让 MAVROS 看到"老位姿"而不是真断流，导致 PX4 EKF2 内部判断为"长时间不新鲜"
#    而触发更长的恢复延迟。
# 2. 订阅 QOS: BEST_EFFORT -> RELIABLE。
#    原注释说"Fast-LIO 发的是传感器数据(Best Effort)"，但 Fast-LIO 在
#    laserMapping.cpp:947 用的是 rclcpp 默认 QOS（RELIABLE）。
#    改 RELIABLE 是为了和上游实际一致，并把 QOS 选择从"凑巧能跑"换成"显式正确"。
# 3. stamp 处理: 删除 use_latest_stamp 参数，永远透传 Fast-LIO.header.stamp。
#    原默认 use_latest_stamp=True 时用 get_clock().now()，会把 ROS 节点时间当作
#    sensor 时间，PX4 端 EKF2 时间对齐检查可能不通过。
# 4. NaN/Inf 检查: 新增 _is_finite_pose / _is_finite_twist。
#    原版完全没检查，Fast-LIO IKd-tree 短暂退化时 twist 先出 NaN，会污染整条
#    vision_pose 导致 MAVROS 拒收。事件驱动后这条暴露概率 100%，必须加。
# 5. (covariance 取消: v2 与 v1 一样只发 PoseStamped / TwistStamped)
#    原版在 20Hz 定时器下 latest_odom is None 时静默；事件驱动后 Fast-LIO 死透时
#    节点会完全静默。加 watchdog 在 1s 阈值后节流 warn，方便快速发现上游断流。
# 7. QOS 发送端: 显式 RELIABLE+VOLATILE+KEEP_LAST(10)。
#    原版 create_publisher(PoseStamped, ..., 10) 用 rclpy 默认 QOS（碰巧也是 RELIABLE），
#    显式写出更易读。MAVROS 端 vision_pose 订阅是 RELIABLE，匹配。
# 8. 节点名 / 类名 / 入口: 全部加 V2 后缀，避免和原版同名冲突。
#    如果想替换原版，把 setup.py 里 console_scripts 的 executable target 改成 v2
#    这个文件即可。或者直接把 v2 文件覆盖原版。
#
# 兼容性:
# - 默认参数 (input_topic, pose_output_topic, twist_output_topic, frame_id) 与原版相同。
# - 不再支持的参数: publish_rate_hz, use_latest_stamp。如果 launch 文件里声明了这俩
#   参数但指向 v2 节点，rclpy 会 warn "unused launch arg" 而不报错，行为正常。
