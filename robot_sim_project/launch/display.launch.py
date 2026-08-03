import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_name = "robot_sim_project"
    urdf_file = os.path.join(
        get_package_share_directory(package_name),
        "urdf",
        "robot_arm.urdf.xacro",
    )

    with open(urdf_file, "r", encoding="utf-8") as file:
        robot_description = file.read()

    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", os.path.join(
                get_package_share_directory(package_name),
                "rviz",
                "robot_arm.rviz",
            )],
        ),
    ])