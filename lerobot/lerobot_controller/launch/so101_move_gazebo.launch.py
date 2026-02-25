import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    lerobot_controller_dir = get_package_share_directory('lerobot_controller')
    lerobot_description_dir = get_package_share_directory('lerobot_description')

    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(lerobot_controller_dir, 'launch', 'so101_controller.launch.py')
        )
    )

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(lerobot_description_dir, 'launch', 'so101_gazebo.launch.py')
        )
    )

    return LaunchDescription([
        controller_launch,
        gazebo_launch
    ])
