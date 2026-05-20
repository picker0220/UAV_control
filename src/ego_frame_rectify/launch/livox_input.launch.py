from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ego_frame_rectify',
            executable='livox_input_rectify_node',
            name='livox_input_rectify_node',
            output='screen',
            parameters=[{
                'input_imu_topic': '/livox/imu',
                'output_imu_topic': '/livox/imu_rect',

                'input_lidar_topic': '/livox/lidar',
                'output_lidar_topic': '/livox/lidar_rect',

                'output_imu_frame': 'livox_imu_rect',
                'output_lidar_frame': 'livox_lidar_rect',

                # 这里填你的回正旋转参数，单位是弧度
                'roll': 0.0,
                'pitch': -0.441,
                'yaw': 3.1415926,
            }]
        ),
    ])