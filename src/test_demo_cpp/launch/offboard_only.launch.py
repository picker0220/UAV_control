from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    """
    仅启动Offboard模式节点，用于测试观察FastLIO位置
    不解锁，安全模式
    """
    
    return LaunchDescription([
        DeclareLaunchArgument(
            'auto_arm',
            default_value='false',
            description='Auto arm (WARNING: motors will spin if true)'
        ),
        
        DeclareLaunchArgument(
            'delay',
            default_value='3.0',
            description='Seconds to wait before switching to OFFBOARD'
        ),
        
        Node(
            package='test_demo_cpp',
            executable='offboard_test',
            name='offboard_test',
            output='screen',
            parameters=[{
                'auto_arm': LaunchConfiguration('auto_arm'),
                'setpoint_rate_hz': 20.0,
                'mode_switch_delay_s': LaunchConfiguration('delay')
            }],
            # 在控制台显示彩色输出
            emulate_tty=True
        ),
    ])