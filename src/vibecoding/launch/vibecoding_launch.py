#!/usr/bin/env python3
"""
统一启动文件 - 启动所有VibeCoding无人机控制节点
"""

import os
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """生成启动描述"""

    # 核心类型
    common_types_path = os.path.join(
        os.path.dirname(__file__), 'src/common/core_types.py'
    )

    nodes = [
        # 1. 健康检查节点
        Node(
            package='vibecoding',
            executable='health_check_node',
            name='health_check',
            output='screen',
            parameters=[{'use_sim_time': False}]
        ),

        # 2. 传感器融合节点
        Node(
            package='vibecoding',
            executable='sensor_sync_node',
            name='sensor_sync',
            output='screen',
            parameters=[{'use_sim_time': False}]
        ),

        # 3. 飞行控制节点
        Node(
            package='vibecoding',
            executable='flight_control_node',
            name='flight_control',
            output='screen',
            parameters=[{'use_sim_time': False}]
        ),

        # 4. 云台控制节点
        Node(
            package='vibecoding',
            executable='gimbal_controller_node',
            name='gimbal_controller',
            output='screen',
            parameters=[{'use_sim_time': False}]
        ),

        # 5. 灯光控制节点
        Node(
            package='vibecoding',
            executable='lights_control_node',
            name='lights_control',
            output='screen',
            parameters=[{'use_sim_time': False}]
        ),

        # 6. 半自动巡检节点
        Node(
            package='vibecoding',
            executable='semi_autonomous_patrol_node',
            name='semi_autonomous_patrol',
            output='screen',
            parameters=[{'use_sim_time': False}]
        ),
    ]

    return LaunchDescription(nodes)


if __name__ == '__main__':
    # 单独测试某个节点
    import sys
    if len(sys.argv) > 1:
        node_name = sys.argv[1]
        print(f'Testing node: {node_name}')
    else:
        print('Starting all VibeCoding nodes...')
        from launch import launch
        launch(generate_launch_description())