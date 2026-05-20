import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='test_demo',     # 包名变成了 px4_bridge
            executable='odom_bridge', # 节点入口名
            name='odom_bridge_node',
            output='screen',
            parameters=[{
                'input_topic': '/Odometry',
                'output_topic': '/mavros/vision_pose/pose',
                'target_frame_id': 'odom',
                'child_frame_id': 'base_link'
            }]
        )
    ])