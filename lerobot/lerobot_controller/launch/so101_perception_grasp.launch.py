import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.substitutions import Command, LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    lerobot_description = get_package_share_directory("lerobot_description")
    lerobot_controller = get_package_share_directory("lerobot_controller")
    lerobot_moveit = get_package_share_directory("lerobot_moveit")

    # Model argument
    model_arg = DeclareLaunchArgument(name="model", default_value=os.path.join(
                                        lerobot_description, "urdf", "so101.urdf.xacro"
                                      ),
                                      description="Absolute path to robot urdf file"
    )

    # Set Gazebo resource path
    gazebo_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=[str(Path(lerobot_description).parent.resolve())]
    )

    # Robot description
    robot_description = ParameterValue(Command([
        "xacro ",
        LaunchConfiguration("model"),
    ]), value_type=str)

    # Robot state publisher
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}]
    )

    # Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory("ros_gz_sim"), "launch"), "/gz_sim.launch.py"]),
        launch_arguments=[("gz_args", [" -v 4 -r empty.sdf "])]
    )

    # Spawn entity in Gazebo
    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=["-topic", "robot_description", "-name", "so101"],
    )

    # ROS-GZ bridges
    gz_ros2_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]
    )

    # Camera bridges - Gazebo to ROS2
    camera_bridge_rgb = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/camera/rgb/image_raw@sensor_msgs/msg/Image[gz.msgs.Image"],
        output="screen"
    )

    camera_bridge_depth = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/camera/depth/image_raw@sensor_msgs/msg/Image[gz.msgs.Image"],
        output="screen"
    )

    camera_info_bridge_rgb = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/camera/rgb/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"],
        output="screen"
    )

    camera_info_bridge_depth = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/camera/depth/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"],
        output="screen"
    )

    # Controller manager
    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            os.path.join(lerobot_controller, "config", "so101_controllers.yaml"),
            {"robot_description": robot_description}
        ],
        output="screen"
    )

    # Spawn controllers
    spawn_arm_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller"],
        output="screen"
    )

    spawn_gripper_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller"],
        output="screen"
    )

    spawn_joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
        output="screen"
    )

    # MoveIt (delayed start)
    moveit_config = (
        MoveItConfigsBuilder("so101", package_name="lerobot_moveit")
        .robot_description(file_path=os.path.join(lerobot_description, "urdf", "so101.urdf.xacro"))
        .robot_description_semantic(file_path=os.path.join(lerobot_moveit, "config", "so101.srdf"))
        .trajectory_execution(file_path=os.path.join(lerobot_moveit, "config", "moveit_controllers.yaml"))
        .to_moveit_configs()
    )

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict(), {"use_sim_time": True}, {"publish_robot_description_semantic": True}],
        arguments=["--ros-args", "--log-level", "info"]
    )

    # Object Detection Node
    object_detection_node = Node(
        package="lerobot_controller",
        executable="object_detection",
        name="object_detection",
        output="screen",
        parameters=[{"use_sim_time": True}],
        remappings=[
            ("/camera/color/image_raw", "/camera/rgb/image_raw"),
            ("/camera/color/camera_info", "/camera/rgb/camera_info"),
        ]
    )

    # Grasp Planner Node
    grasp_planner_node = Node(
        package="lerobot_controller",
        executable="grasp_planner",
        name="grasp_planner",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "arm_group_name": "arm",
            "gripper_group_name": "gripper",
            "planning_time": 10.0,
            "gripper_open_pos": 0.0,
            "gripper_close_pos": 0.5,
            "approach_distance": 0.1,
            "lift_height": 0.15,
        }]
    )

    # RViz (optional, for visualization)
    rviz_config_path = os.path.join(lerobot_moveit, "config", "moveit.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config_path],
        parameters=[moveit_config.robot_description,
                    moveit_config.robot_description_semantic,
                    moveit_config.robot_description_kinematics,
                    moveit_config.joint_limits,
                    {"use_sim_time": True}]
    )

    return LaunchDescription([
        # Arguments
        model_arg,
        gazebo_resource_path,

        # Core robot bringup
        robot_state_publisher_node,
        gazebo,
        gz_spawn_entity,
        gz_ros2_bridge,
        camera_bridge_rgb,
        camera_bridge_depth,
        camera_info_bridge_rgb,
        camera_info_bridge_depth,

        # Controllers (delayed)
        TimerAction(period=2.0, actions=[
            controller_manager,
        ]),
        TimerAction(period=4.0, actions=[
            spawn_joint_state_broadcaster,
            spawn_arm_controller,
            spawn_gripper_controller,
        ]),

        # MoveIt (delayed)
        TimerAction(period=4.0, actions=[
            move_group_node,
            rviz_node,
        ]),

        # Perception and planning (delayed)
        TimerAction(period=6.0, actions=[
            object_detection_node,
            grasp_planner_node,
        ]),
    ])