import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    package_name = "robot_sim_project"
    package_share = get_package_share_directory(package_name)

    xacro_file = os.path.join(
        package_share,
        "urdf",
        "robot_arm.urdf.xacro",
    )

    robot_description = xacro.process_file(xacro_file).toxml()

    return LaunchDescription([
        ExecuteProcess(
            cmd=["gz", "sim", "-r", "empty.sdf"],
            additional_env={"LIBGL_ALWAYS_SOFTWARE": "1"},
            output="screen",
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
            output="screen",
        ),
        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package="ros_gz_sim",
                    executable="create",
                    arguments=[
                        "-name", "simple_robot_arm",
                        "-topic", "robot_description",
                        "-x", "0",
                        "-y", "0",
                        "-z", "0",
                    ],
                    output="screen",
                ),
            ],
        ),
    ])
