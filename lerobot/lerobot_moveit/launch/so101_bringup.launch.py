import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("lerobot_description"),
                "launch",
                "so101_gazebo.launch.py",
            )
        )
    )

    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("lerobot_controller"),
                "launch",
                "so101_controller.launch.py",
            )
        ),
        launch_arguments={"is_sim": "True"}.items(),
    )

    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("lerobot_moveit"),
                "launch",
                "so101_moveit.launch.py",
            )
        ),
        launch_arguments={"is_sim": "True"}.items(),
    )

    delayed_moveit_launch = TimerAction(period=3.0, actions=[moveit_launch])

    return LaunchDescription(
        [
            description_launch,
            controller_launch,
            delayed_moveit_launch,
        ]
    )
