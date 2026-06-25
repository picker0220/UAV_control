#!/usr/bin/env python3
"""odom_to_vision_pose_node_v3

基于 v2 增加 NWU -> ENU 坐标系转换。
- v2 直接把 Fast-LIO /Odometry (NWU, frame=camera_init) 转发给 PX4,
  PX4 EKF2 内部把 NWU 数字当 ENU 存, 跟 flight_control_node 转发的
  ENU setpoint 坐标系不一致 -> PX4 看 setpoint 跟当前位置差 3m+,
  飞机朝错方向飞或 OFFBOARD 失守 -> AUTO.LAND.
- v3 转发前做 NWU->ENU 转换, PX4 内部 local_position = 真 ENU,
  跟 flight_control_node 转发的 ENU setpoint 一致.

相对 v2 的差异:
- imports: 加 Quaternion
- 加 helper: _yaw_from_quat, _quat_from_yaw, _nwu_to_enu_pos, _nwu_to_enu_yaw
- 加参数: convert_nwu_to_enu (默认 True, 适配真机; 仿真场景设 False)
- odom_callback 转发前按 convert_nwu_to_enu 走分支
"""

from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, Quaternion, TwistStamped
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy


def _yaw_from_quat(q) -> float:
    """从 geometry_msgs Quaternion 提取 yaw (Z 轴旋转角, rad)."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _quat_from_yaw(yaw: float) -> Quaternion:
    """构造一个只绕 Z 轴旋转 yaw 角度的四元数 (x=0, y=0)."""
    half = 0.5 * yaw
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(half)
    q.w = math.cos(half)
    return q


def _nwu_to_enu_pos(x_nwu: float, y_nwu: float, z_nwu: float):
    """NWU (北西上) -> ENU (东北上) 位置转换.

    ENU_x (东) = -NWU_y (西)
    ENU_y (北) =  NWU_x (北)
    ENU_z (上) =  NWU_z (上)
    """
    return (-y_nwu, x_nwu, z_nwu)


def _nwu_to_enu_yaw(yaw_nwu: float) -> float:
    """NWU yaw -> ENU yaw. ENU "东" 对应 NWU "-西", 相差 -pi/2."""
    return yaw_nwu - math.pi / 2.0


class OdomToVisionPoseNodeV3(Node):
    def __init__(self):
        super().__init__('odom_to_vision_pose_node_v3')

        # ---- Parameters ----
        self.declare_parameter('input_topic', '/Odometry')
        self.declare_parameter('pose_output_topic', '/mavros/vision_pose/pose')
        self.declare_parameter('twist_output_topic', '/mavros/vision_pose/twist')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('child_frame_id', 'base_link')
        # watchdog: 超过这么久没收到 /Odometry 就节流告警
        self.declare_parameter('watchdog_timeout_sec', 1.0)
        # 是否做 NWU->ENU 坐标系转换. True (默认) 是真机 Fast-LIO 场景.
        # 上游已经是 ENU (如 gazebo_truth_odom_relay_node) 时设 False.
        self.declare_parameter('convert_nwu_to_enu', True)
        # (no covariance; v3 uses PoseStamped/TwistStamped)

        input_topic = self.get_parameter('input_topic').value
        pose_output_topic = self.get_parameter('pose_output_topic').value
        twist_output_topic = self.get_parameter('twist_output_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.child_frame_id = self.get_parameter('child_frame_id').value
        self.watchdog_timeout_sec = float(self.get_parameter('watchdog_timeout_sec').value)
        self.convert_nwu_to_enu = bool(self.get_parameter('convert_nwu_to_enu').value)

        # ---- 订阅 RELIABLE 以匹配 Fast-LIO 默认 QOS ----
        qos_sub = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # ---- 发布 RELIABLE; MAVROS 端 vision_pose 订阅是 RELIABLE, 匹配 ----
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
        self._watchdog_timer = self.create_timer(1.0, self._watchdog_tick)

        self.get_logger().info(
            f'OdomToVisionPoseNodeV3 started: {input_topic} -> '
            f'{pose_output_topic} / {twist_output_topic}, '
            f'frame_id={self.frame_id}, watchdog={self.watchdog_timeout_sec}s, '
            f'convert_nwu_to_enu={self.convert_nwu_to_enu}'
        )

    # ------------------------------------------------------------------
    # Core: event-driven publish. 收到一帧 /Odometry 就 publish 一帧 vision_pose.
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

        # stamp 透传 Fast-LIO.header.stamp.
        stamp = msg.header.stamp

        # ---- pose: 按 convert_nwu_to_enu 决定是否做 NWU->ENU 转换 ----
        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = self.frame_id

        if self.convert_nwu_to_enu:
            x_enu, y_enu, z_enu = _nwu_to_enu_pos(
                msg.pose.pose.position.x,
                msg.pose.pose.position.y,
                msg.pose.pose.position.z,
            )
            pose_msg.pose.position.x = x_enu
            pose_msg.pose.position.y = y_enu
            pose_msg.pose.position.z = z_enu

            yaw_nwu = _yaw_from_quat(msg.pose.pose.orientation)
            pose_msg.pose.orientation = _quat_from_yaw(_nwu_to_enu_yaw(yaw_nwu))
        else:
            pose_msg.pose.position = msg.pose.pose.position
            pose_msg.pose.orientation = msg.pose.pose.orientation

        # ---- twist: 同上 ----
        twist_msg = TwistStamped()
        twist_msg.header.stamp = stamp
        twist_msg.header.frame_id = self.frame_id

        if self.convert_nwu_to_enu:
            vx_enu, vy_enu, vz_enu = _nwu_to_enu_pos(
                msg.twist.twist.linear.x,
                msg.twist.twist.linear.y,
                msg.twist.twist.linear.z,
            )
            twist_msg.twist.linear.x = vx_enu
            twist_msg.twist.linear.y = vy_enu
            twist_msg.twist.linear.z = vz_enu

            # angular: roll_rate/pitch_rate 跟着 x/y 翻转, yaw_rate 在 z 上不变.
            twist_msg.twist.angular.x = msg.twist.twist.angular.y
            twist_msg.twist.angular.y = -msg.twist.twist.angular.x
            twist_msg.twist.angular.z = msg.twist.twist.angular.z
        else:
            twist_msg.twist.linear = msg.twist.twist.linear
            twist_msg.twist.angular = msg.twist.twist.angular

        self.pose_pub.publish(pose_msg)
        self.twist_pub.publish(twist_msg)

    # ------------------------------------------------------------------
    # Watchdog: 1Hz 打印上游断流时长. > watchdog_timeout_sec 节流 warn.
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
    node = OdomToVisionPoseNodeV3()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


# === v3 CHANGES ===  (相对 odom_to_vision_pose_node_v2.py)
#
# 1. 坐标系转换 (核心修复): Fast-LIO 默认输出 NWU (北西上, camera_init 系),
#    PX4 EKF2 期望 ENU (东北上). v2 直接转发导致 PX4 内部 local_position
#    把 NWU 数字当 ENU 存, 跟 flight_control_node 转发的 ENU setpoint
#    坐标系不一致 -> PX4 看 setpoint 跟当前位置差 3m+, OFFBOARD 失守 ->
#    AUTO.LAND. v3 转发前做 NWU->ENU 位置 + yaw + 速度转换, PX4 内部
#    local_position 变成"真 ENU", 跟 ENU setpoint 一致.
# 2. 参数开关: convert_nwu_to_enu (默认 True). 上游已经是 ENU
#    (如 gazebo_truth_odom_relay_node) 时启动时加
#    `-p convert_nwu_to_enu:=False` 即可关掉转换, 行为退化为 v2.
# 3. 节点名 / 类名 / 入口: 全部加 V3 后缀, 不影响 v2 运行, 可同时存在.
