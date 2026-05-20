#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import copy
from typing import Tuple

import numpy as np
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Imu
from livox_ros_driver2.msg import CustomMsg


def rpy_to_rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """
    R = Rz(yaw) * Ry(pitch) * Rx(roll)

    使用方式：
    v_rect = R * v_raw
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


def rotate_covariance_3x3(cov_list, R: np.ndarray):
    """
    对 IMU covariance 做旋转：
    cov_new = R * cov_old * R^T
    """
    if len(cov_list) != 9:
        return cov_list

    if cov_list[0] == -1.0:
        return cov_list

    cov = np.array(cov_list, dtype=np.float64).reshape(3, 3)
    cov_new = R @ cov @ R.T
    return cov_new.reshape(-1).tolist()


class LivoxInputRectifyNode(Node):
    def __init__(self):
        super().__init__('livox_input_rectify_node')

        self.declare_parameter('input_imu_topic', '/livox/imu')
        self.declare_parameter('output_imu_topic', '/livox/imu_rect')

        self.declare_parameter('input_lidar_topic', '/livox/lidar')
        self.declare_parameter('output_lidar_topic', '/livox/lidar_rect')

        self.declare_parameter('output_imu_frame', 'livox_imu_rect')
        self.declare_parameter('output_lidar_frame', 'livox_lidar_rect')

        # 旋转角，单位：弧度
        self.declare_parameter('roll', 0.0)
        self.declare_parameter('pitch', 0.0)
        self.declare_parameter('yaw', 0.0)

        self.input_imu_topic = self.get_parameter('input_imu_topic').value
        self.output_imu_topic = self.get_parameter('output_imu_topic').value

        self.input_lidar_topic = self.get_parameter('input_lidar_topic').value
        self.output_lidar_topic = self.get_parameter('output_lidar_topic').value

        self.output_imu_frame = self.get_parameter('output_imu_frame').value
        self.output_lidar_frame = self.get_parameter('output_lidar_frame').value

        self.roll = float(self.get_parameter('roll').value)
        self.pitch = float(self.get_parameter('pitch').value)
        self.yaw = float(self.get_parameter('yaw').value)

        self.R = rpy_to_rotation_matrix(self.roll, self.pitch, self.yaw)

        self.get_logger().info('LivoxInputRectifyNode started.')
        self.get_logger().info(f'input_imu_topic    = {self.input_imu_topic}')
        self.get_logger().info(f'output_imu_topic   = {self.output_imu_topic}')
        self.get_logger().info(f'input_lidar_topic  = {self.input_lidar_topic}')
        self.get_logger().info(f'output_lidar_topic = {self.output_lidar_topic}')
        self.get_logger().info(f'output_imu_frame   = {self.output_imu_frame}')
        self.get_logger().info(f'output_lidar_frame = {self.output_lidar_frame}')
        self.get_logger().info(f'rpy(rad) = [{self.roll}, {self.pitch}, {self.yaw}]')
        self.get_logger().info(f'R = \n{self.R}')

        self.imu_pub = self.create_publisher(Imu, self.output_imu_topic, 100)
        self.lidar_pub = self.create_publisher(CustomMsg, self.output_lidar_topic, 20)

        self.imu_sub = self.create_subscription(
            Imu,
            self.input_imu_topic,
            self.imu_callback,
            100
        )

        self.lidar_sub = self.create_subscription(
            CustomMsg,
            self.input_lidar_topic,
            self.lidar_callback,
            20
        )

    def rotate_vec(self, x: float, y: float, z: float) -> Tuple[float, float, float]:
        v = np.array([x, y, z], dtype=np.float64)
        v2 = self.R @ v
        return float(v2[0]), float(v2[1]), float(v2[2])

    def imu_callback(self, msg: Imu):
        out = copy.deepcopy(msg)

        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.output_imu_frame

        wx, wy, wz = self.rotate_vec(
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z
        )

        ax, ay, az = self.rotate_vec(
            msg.linear_acceleration.x,
            msg.linear_acceleration.y,
            msg.linear_acceleration.z
        )

        out.angular_velocity.x = wx
        out.angular_velocity.y = wy
        out.angular_velocity.z = wz

        out.linear_acceleration.x = ax
        out.linear_acceleration.y = ay
        out.linear_acceleration.z = az

        out.angular_velocity_covariance = rotate_covariance_3x3(
            msg.angular_velocity_covariance,
            self.R
        )

        out.linear_acceleration_covariance = rotate_covariance_3x3(
            msg.linear_acceleration_covariance,
            self.R
        )

        # Livox 原始 IMU 的 orientation 通常无效。
        # FAST_LIO2 主要使用 gyro 和 acc。
        out.orientation = msg.orientation
        out.orientation_covariance = msg.orientation_covariance

        self.imu_pub.publish(out)

    def lidar_callback(self, msg: CustomMsg):
        out = copy.deepcopy(msg)

        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.output_lidar_frame

        for i in range(len(out.points)):
            x = float(out.points[i].x)
            y = float(out.points[i].y)
            z = float(out.points[i].z)

            x2, y2, z2 = self.rotate_vec(x, y, z)

            out.points[i].x = x2
            out.points[i].y = y2
            out.points[i].z = z2

        self.lidar_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = LivoxInputRectifyNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()