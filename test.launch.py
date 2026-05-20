import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    odom_topic  = LaunchConfiguration('odom_topic')
    cloud_topic = LaunchConfiguration('cloud_topic')
    frame_id    = LaunchConfiguration('frame_id')

    map_size_x  = LaunchConfiguration('map_size_x')
    map_size_y  = LaunchConfiguration('map_size_y')
    map_size_z  = LaunchConfiguration('map_size_z')

    max_vel = LaunchConfiguration('max_vel')
    max_acc = LaunchConfiguration('max_acc')
    planning_horizon = LaunchConfiguration('planning_horizon')

    declare = [
        DeclareLaunchArgument('odom_topic',  default_value='/Odometry'),
        DeclareLaunchArgument('cloud_topic', default_value='/cloud_registered'),
        DeclareLaunchArgument('frame_id',    default_value='camera_init'),

        DeclareLaunchArgument('map_size_x', default_value='42.0'),
        DeclareLaunchArgument('map_size_y', default_value='30.0'),
        DeclareLaunchArgument('map_size_z', default_value='5.0'),

        DeclareLaunchArgument('max_vel', default_value='2.0'),
        DeclareLaunchArgument('max_acc', default_value='3.0'),
        DeclareLaunchArgument('planning_horizon', default_value='7.5'),
    ]

    ego = Node(
        package='ego_planner',
        executable='ego_planner_node',
        name='ego_planner_node',
        output='screen',
        remappings=[
            ('odom_world', odom_topic),

            ('grid_map/odom',  odom_topic),
            ('grid_map/cloud', cloud_topic),

            # 建议显式 remap 输出，便于 RViz 检查
            ('grid_map/occupancy_inflate', '/grid_map/occupancy_inflate'),

            ('goal_point', '/ego_goal_point'),
        ],
        parameters=[
            # FSM
            {'fsm/flight_type': 1},
            {'fsm/planning_horizon': planning_horizon},
            {'fsm/thresh_replan_time': 0.5},
            {'fsm/realworld_experiment': True},
            {'fsm/fail_safe': True},

            # Grid map：对齐 ROS1 成功配置的关键参数
            {'grid_map/frame_id': frame_id},
            {'grid_map/pose_type': 1},

            {'grid_map/resolution': 0.1},
            {'grid_map/map_size_x': map_size_x},
            {'grid_map/map_size_y': map_size_y},
            {'grid_map/map_size_z': map_size_z},

            {'grid_map/local_update_range_x': 5.5},
            {'grid_map/local_update_range_y': 5.5},
            {'grid_map/local_update_range_z': 4.5},

            {'grid_map/obstacles_inflation': 0.249},   # 对齐你 ROS1 成功版的量级
            {'grid_map/local_map_margin': 10},
            {'grid_map/ground_height': -0.01},

            # LiDAR-only：关闭深度滤波
            {'grid_map/use_depth_filter': False},
            # 如果你这版参数支持，建议加上（不支持也不影响）
            {'grid_map/no_depth': True},

            # local fusion（ROS1 成功版全给了，建议你也给全）
            {'grid_map/p_hit': 0.65},
            {'grid_map/p_miss': 0.35},
            {'grid_map/p_min': 0.12},
            {'grid_map/p_max': 0.90},
            {'grid_map/p_occ': 0.80},

            {'grid_map/min_ray_length': 0.2},
            {'grid_map/max_ray_length': 5.0},

            {'grid_map/virtual_ceil_height': 2.9},
            {'grid_map/visualization_truncate_height': 2.8},
            {'grid_map/show_occ_time': False},

            # Planner manager
            {'manager/max_vel': max_vel},
            {'manager/max_acc': max_acc},
            {'manager/planning_horizon': planning_horizon},

            # B-spline limits
            {'bspline/limit_vel': max_vel},
            {'bspline/limit_acc': max_acc},
        ]
    )

    ld = LaunchDescription()
    for a in declare:
        ld.add_action(a)
    ld.add_action(ego)
    return ld
