#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import struct
from typing import List, Tuple

import numpy as np
import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2


def rpy_to_rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """
    R = Rz(yaw) * Ry(pitch) * Rx(roll)
    """
    cr = math.cos(roll)
    sr = math.sin(roll)
    cp = math.cos(pitch)
    sp = math.sin(pitch)
    cy = math.cos(yaw)
    sy = math.sin(yaw)

    rx = np.array([
        [1.0, 0.0, 0.0],
        [0.0, cr, -sr],
        [0.0, sr, cr]
    ], dtype=np.float64)

    ry = np.array([
        [cp, 0.0, sp],
        [0.0, 1.0, 0.0],
        [-sp, 0.0, cp]
    ], dtype=np.float64)

    rz = np.array([
        [cy, -sy, 0.0],
        [sy, cy, 0.0],
        [0.0, 0.0, 1.0]
    ], dtype=np.float64)

    return rz @ ry @ rx


def quaternion_to_rotation_matrix(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """
    四元数转旋转矩阵
    """
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-12:
        return np.eye(3, dtype=np.float64)

    qx /= norm
    qy /= norm
    qz /= norm
    qw /= norm

    xx = qx * qx
    yy = qy * qy
    zz = qz * qz
    xy = qx * qy
    xz = qx * qz
    yz = qy * qz
    wx = qw * qx
    wy = qw * qy
    wz = qw * qz

    R = np.array([
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz),       2.0 * (xz + wy)],
        [2.0 * (xy + wz),       1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy),       2.0 * (yz + wx),       1.0 - 2.0 * (xx + yy)]
    ], dtype=np.float64)

    return R


def rotation_matrix_to_quaternion(R: np.ndarray) -> Tuple[float, float, float, float]:
    """
    旋转矩阵转四元数，返回 (qx, qy, qz, qw)
    """
    trace = R[0, 0] + R[1, 1] + R[2, 2]

    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * s
        qx = (R[2, 1] - R[1, 2]) / s
        qy = (R[0, 2] - R[2, 0]) / s
        qz = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s

    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-12:
        return 0.0, 0.0, 0.0, 1.0

    return qx / norm, qy / norm, qz / norm, qw / norm


class RectifyFrameNode(Node):
    def __init__(self):
        super().__init__('rectify_frame_node')

        # ---------------------------
        # 参数
        # ---------------------------
        self.declare_parameter('input_odom_topic', '/Odometry')
        self.declare_parameter('output_odom_topic', '/ego_odom')

        self.declare_parameter('input_cloud_topic', '/cloud_registered')
        self.declare_parameter('output_cloud_topic', '/ego_cloud')

        self.declare_parameter('use_pose_topic', False)
        self.declare_parameter('input_pose_topic', '/camera_pose')
        self.declare_parameter('output_pose_topic', '/ego_pose')

        self.declare_parameter('input_frame', 'camera_init')
        self.declare_parameter('output_frame', 'planner_world')

        # 平移
        self.declare_parameter('tx', 0.0)
        self.declare_parameter('ty', 0.0)
        self.declare_parameter('tz', 0.0)

        # 旋转，单位：弧度
        self.declare_parameter('roll', 0.0)
        self.declare_parameter('pitch', 0.0)
        self.declare_parameter('yaw', 0.0)

        self.input_odom_topic = self.get_parameter('input_odom_topic').value
        self.output_odom_topic = self.get_parameter('output_odom_topic').value
        self.input_cloud_topic = self.get_parameter('input_cloud_topic').value
        self.output_cloud_topic = self.get_parameter('output_cloud_topic').value

        self.use_pose_topic = self.get_parameter('use_pose_topic').value
        self.input_pose_topic = self.get_parameter('input_pose_topic').value
        self.output_pose_topic = self.get_parameter('output_pose_topic').value

        self.input_frame = self.get_parameter('input_frame').value
        self.output_frame = self.get_parameter('output_frame').value

        self.tx = float(self.get_parameter('tx').value)
        self.ty = float(self.get_parameter('ty').value)
        self.tz = float(self.get_parameter('tz').value)

        self.roll = float(self.get_parameter('roll').value)
        self.pitch = float(self.get_parameter('pitch').value)
        self.yaw = float(self.get_parameter('yaw').value)

        self.t_rect = np.array([self.tx, self.ty, self.tz], dtype=np.float64)
        self.R_rect = rpy_to_rotation_matrix(self.roll, self.pitch, self.yaw)

        self.get_logger().info('RectifyFrameNode started.')
        self.get_logger().info(f'input_frame  = {self.input_frame}')
        self.get_logger().info(f'output_frame = {self.output_frame}')
        self.get_logger().info(
            f'translation = [{self.tx}, {self.ty}, {self.tz}]'
        )
        self.get_logger().info(
            f'rpy(rad)    = [{self.roll}, {self.pitch}, {self.yaw}]'
        )

        # ---------------------------
        # 发布器
        # ---------------------------
        self.odom_pub = self.create_publisher(Odometry, self.output_odom_topic, 10)
        self.cloud_pub = self.create_publisher(PointCloud2, self.output_cloud_topic, 10)

        if self.use_pose_topic:
            self.pose_pub = self.create_publisher(PoseStamped, self.output_pose_topic, 10)
        else:
            self.pose_pub = None

        # ---------------------------
        # 订阅器
        # ---------------------------
        self.odom_sub = self.create_subscription(
            Odometry,
            self.input_odom_topic,
            self.odom_callback,
            10
        )

        self.cloud_sub = self.create_subscription(
            PointCloud2,
            self.input_cloud_topic,
            self.cloud_callback,
            10
        )

        if self.use_pose_topic:
            self.pose_sub = self.create_subscription(
                PoseStamped,
                self.input_pose_topic,
                self.pose_callback,
                10
            )
        else:
            self.pose_sub = None

    def transform_position(self, p: np.ndarray) -> np.ndarray:
        return self.R_rect @ p + self.t_rect

    def transform_vector(self, v: np.ndarray) -> np.ndarray:
        return self.R_rect @ v

    def transform_orientation(self, qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float, float]:
        R_in = quaternion_to_rotation_matrix(qx, qy, qz, qw)
        R_out = self.R_rect @ R_in
        return rotation_matrix_to_quaternion(R_out)

    def odom_callback(self, msg: Odometry):
        out = Odometry()

        out.header = msg.header
        out.header.frame_id = self.output_frame
        out.child_frame_id = msg.child_frame_id

        # 位置
        p_in = np.array([
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.position.z
        ], dtype=np.float64)

        p_out = self.transform_position(p_in)

        out.pose.pose.position.x = float(p_out[0])
        out.pose.pose.position.y = float(p_out[1])
        out.pose.pose.position.z = float(p_out[2])

        # 姿态
        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w

        qx2, qy2, qz2, qw2 = self.transform_orientation(qx, qy, qz, qw)

        out.pose.pose.orientation.x = float(qx2)
        out.pose.pose.orientation.y = float(qy2)
        out.pose.pose.orientation.z = float(qz2)
        out.pose.pose.orientation.w = float(qw2)

        # 协方差先直接保留
        out.pose.covariance = msg.pose.covariance

        # 线速度
        v_in = np.array([
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y,
            msg.twist.twist.linear.z
        ], dtype=np.float64)
        v_out = self.transform_vector(v_in)

        out.twist.twist.linear.x = float(v_out[0])
        out.twist.twist.linear.y = float(v_out[1])
        out.twist.twist.linear.z = float(v_out[2])

        # 角速度
        w_in = np.array([
            msg.twist.twist.angular.x,
            msg.twist.twist.angular.y,
            msg.twist.twist.angular.z
        ], dtype=np.float64)
        w_out = self.transform_vector(w_in)

        out.twist.twist.angular.x = float(w_out[0])
        out.twist.twist.angular.y = float(w_out[1])
        out.twist.twist.angular.z = float(w_out[2])

        out.twist.covariance = msg.twist.covariance

        self.odom_pub.publish(out)

    def pose_callback(self, msg: PoseStamped):
        out = PoseStamped()
        out.header = msg.header
        out.header.frame_id = self.output_frame

        p_in = np.array([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z
        ], dtype=np.float64)

        p_out = self.transform_position(p_in)

        out.pose.position.x = float(p_out[0])
        out.pose.position.y = float(p_out[1])
        out.pose.position.z = float(p_out[2])

        qx = msg.pose.orientation.x
        qy = msg.pose.orientation.y
        qz = msg.pose.orientation.z
        qw = msg.pose.orientation.w

        qx2, qy2, qz2, qw2 = self.transform_orientation(qx, qy, qz, qw)

        out.pose.orientation.x = float(qx2)
        out.pose.orientation.y = float(qy2)
        out.pose.orientation.z = float(qz2)
        out.pose.orientation.w = float(qw2)

        if self.pose_pub is not None:
            self.pose_pub.publish(out)
    def cloud_callback(self, msg: PointCloud2):
        """
        保留以下字段：
        x, y, z, normal_x, normal_y, normal_z, intensity, curvature

        对 xyz 做刚体变换；
        对 normal 向量只做旋转，不做平移；
        intensity / curvature 原样保留。

        重新构造标准顺序的 PointCloud2，避免原始 fields offset 乱序导致报错。
        """
        transformed_points = []

        required_fields = [
            'x', 'y', 'z',
            'normal_x', 'normal_y', 'normal_z',
            'intensity', 'curvature'
        ]

        msg_field_names = [f.name for f in msg.fields]
        for name in required_fields:
            if name not in msg_field_names:
                self.get_logger().error(f'PointCloud2 missing required field: {name}')
                return

        try:
            for pt in point_cloud2.read_points(
                msg,
                field_names=required_fields,
                skip_nans=False
            ):
                x, y, z, normal_x, normal_y, normal_z, intensity, curvature = pt

                # 1) 点坐标：旋转 + 平移
                p_in = np.array([x, y, z], dtype=np.float64)
                p_out = self.transform_position(p_in)

                # 2) 法向量：只旋转，不平移
                n_in = np.array([normal_x, normal_y, normal_z], dtype=np.float64)
                n_out = self.transform_vector(n_in)

                transformed_points.append((
                    float(p_out[0]),
                    float(p_out[1]),
                    float(p_out[2]),
                    float(n_out[0]),
                    float(n_out[1]),
                    float(n_out[2]),
                    float(intensity),
                    float(curvature),
                ))

            out_header = msg.header
            out_header.frame_id = self.output_frame

            # 重新定义规整的 fields 顺序
            fields = [
                PointField(name='x',         offset=0,  datatype=PointField.FLOAT32, count=1),
                PointField(name='y',         offset=4,  datatype=PointField.FLOAT32, count=1),
                PointField(name='z',         offset=8,  datatype=PointField.FLOAT32, count=1),
                PointField(name='normal_x',  offset=12, datatype=PointField.FLOAT32, count=1),
                PointField(name='normal_y',  offset=16, datatype=PointField.FLOAT32, count=1),
                PointField(name='normal_z',  offset=20, datatype=PointField.FLOAT32, count=1),
                PointField(name='intensity', offset=24, datatype=PointField.FLOAT32, count=1),
                PointField(name='curvature', offset=28, datatype=PointField.FLOAT32, count=1),
            ]

            out_cloud = point_cloud2.create_cloud(
                out_header,
                fields,
                transformed_points
            )

            out_cloud.is_dense = msg.is_dense
            out_cloud.is_bigendian = msg.is_bigendian

            self.cloud_pub.publish(out_cloud)

        except Exception as e:
            self.get_logger().error(f'Failed to transform point cloud: {e}')
    # def cloud_callback(self, msg: PointCloud2):
    #     """
    #     读取原始点云，旋转+平移 xyz，其他字段原样保留
    #     """
    #     field_names = [f.name for f in msg.fields]

    #     if 'x' not in field_names or 'y' not in field_names or 'z' not in field_names:
    #         self.get_logger().warn('PointCloud2 does not contain x/y/z fields, skip.')
    #         return

    #     transformed_points: List[Tuple] = []

    #     try:
    #         for pt in point_cloud2.read_points(msg, field_names=field_names, skip_nans=False):
    #             pt_list = list(pt)

    #             x = float(pt_list[field_names.index('x')])
    #             y = float(pt_list[field_names.index('y')])
    #             z = float(pt_list[field_names.index('z')])

    #             p_in = np.array([x, y, z], dtype=np.float64)
    #             p_out = self.transform_position(p_in)

    #             pt_list[field_names.index('x')] = float(p_out[0])
    #             pt_list[field_names.index('y')] = float(p_out[1])
    #             pt_list[field_names.index('z')] = float(p_out[2])

    #             transformed_points.append(tuple(pt_list))

    #         out_header = msg.header
    #         out_header.frame_id = self.output_frame

    #         out_cloud = point_cloud2.create_cloud(
    #             out_header,
    #             msg.fields,
    #             transformed_points
    #         )

    #         out_cloud.is_dense = msg.is_dense
    #         out_cloud.is_bigendian = msg.is_bigendian
    #         self.cloud_pub.publish(out_cloud)

    #     except Exception as e:
    #         self.get_logger().error(f'Failed to transform point cloud: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = RectifyFrameNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()