#!/usr/bin/env python3
"""First-version onboard launcher for control_function.

Design goal:
- Core nodes on onboard computer run as resident services.
- Ground station only sends commands/states, instead of ssh-starting nodes every time.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_health_check = LaunchConfiguration('use_sim_health_check')
    start_sensor_sync = LaunchConfiguration('start_sensor_sync')
    start_gimbal = LaunchConfiguration('start_gimbal')
    start_lights = LaunchConfiguration('start_lights')
    start_patrol = LaunchConfiguration('start_patrol')
    start_fixed_point_patro = LaunchConfiguration('start_fixed_point_patro')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_health_check', default_value='false'),
        DeclareLaunchArgument('start_sensor_sync', default_value='false'),
        DeclareLaunchArgument('start_gimbal', default_value='true'),
        DeclareLaunchArgument('start_lights', default_value='true'),
        DeclareLaunchArgument('start_patrol', default_value='false'),
        DeclareLaunchArgument('start_fixed_point_patro', default_value='true'),

        Node(
            package='control_function',
            executable='odom_to_vision_pose_node',
            name='odom_to_vision_pose_node',
            output='screen',
        ),
        Node(
            package='control_function',
            executable='health_check_node',
            name='health_check_node',
            output='screen',
            condition=UnlessCondition(use_sim_health_check),
        ),
        Node(
            package='control_function',
            executable='sim_health_check_node',
            name='sim_health_check_node',
            output='screen',
            condition=IfCondition(use_sim_health_check),
        ),
        Node(
            package='control_function',
            executable='flight_control_node',
            name='flight_control_node',
            output='screen',
        ),
        Node(
            package='control_function',
            executable='sensor_sync_node',
            name='sensor_sync_node',
            output='screen',
            condition=IfCondition(start_sensor_sync),
        ),
        Node(
            package='control_function',
            executable='gimbal_controller_node',
            name='gimbal_controller_node',
            output='screen',
            condition=IfCondition(start_gimbal),
        ),
        Node(
            package='control_function',
            executable='lights_control_node',
            name='lights_control_node',
            output='screen',
            condition=IfCondition(start_lights),
        ),
        Node(
            package='control_function',
            executable='semi_autonomous_patrol_node',
            name='semi_autonomous_patrol_node',
            output='screen',
            condition=IfCondition(start_patrol),
        ),
        Node(
            package='control_function',
            executable='fixed_point_patro_node',
            name='fixed_point_patro_node',
            output='screen',
            condition=IfCondition(start_fixed_point_patro),
        ),
    ])
