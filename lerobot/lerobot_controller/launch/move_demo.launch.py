import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument

def generate_launch_description():
    # 每个关节一个参数
    joint1_arg = DeclareLaunchArgument('joint1', default_value='0.0', description='Joint 1 target position')
    joint2_arg = DeclareLaunchArgument('joint2', default_value='0.0', description='Joint 2 target position')
    joint3_arg = DeclareLaunchArgument('joint3', default_value='0.5', description='Joint 3 target position')
    joint4_arg = DeclareLaunchArgument('joint4', default_value='1.0', description='Joint 4 target position')
    joint5_arg = DeclareLaunchArgument('joint5', default_value='1.0', description='Joint 5 target position')

    joint1 = LaunchConfiguration('joint1')
    joint2 = LaunchConfiguration('joint2')
    joint3 = LaunchConfiguration('joint3')
    joint4 = LaunchConfiguration('joint4')
    joint5 = LaunchConfiguration('joint5')

    return LaunchDescription([
        joint1_arg,
        joint2_arg,
        joint3_arg,
        joint4_arg,
        joint5_arg,
        Node(
            package='lerobot_controller',
            executable='move_demo',
            name='move_demo',
            output='screen',
            arguments=[joint1, joint2, joint3, joint4, joint5]
        )
    ])
