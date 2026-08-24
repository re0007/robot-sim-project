import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node

import xacro


def generate_launch_description():
    package_share = get_package_share_directory("robot_sim_project")
    urdf_file = os.path.join(package_share, "urdf", "robot_arm.urdf.xacro")
    world_file = os.path.join(package_share, "worlds", "pick_place_world.sdf")

    robot_description = {
        "robot_description": xacro.process_file(urdf_file).toxml()
    }

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description],
        output="screen",
    )

    gazebo = ExecuteProcess(
        cmd=["gz", "sim", "-r", world_file],
        output="screen",
        additional_env={"LIBGL_ALWAYS_SOFTWARE": "1"},
    )

    red_cube_pose_publisher = Node(
        package="robot_sim_project",
        executable="gazebo_named_pose_publisher.py",
        parameters=[{
            "target_entity_name": "target_cube",
            "output_topic": "/color_sorting/red_cube_pose",
        }],
        output="screen",
    )

    blue_cube_pose_publisher = Node(
        package="robot_sim_project",
        executable="gazebo_named_pose_publisher.py",
        parameters=[{
            "target_entity_name": "target_cube_blue",
            "output_topic": "/color_sorting/blue_cube_pose",
        }],
        output="screen",
    )

    green_cube_pose_publisher = Node(
        package="robot_sim_project",
        executable="gazebo_named_pose_publisher.py",
        parameters=[{
            "target_entity_name": "target_cube_green",
            "output_topic": "/color_sorting/green_cube_pose",
        }],
        output="screen",
    )

    cube_reset_service = Node(
        package="robot_sim_project",
        executable="cube_reset_service.py",
        output="screen",
    )

    color_sorting_scene_reset_service = Node(
        package="robot_sim_project",
        executable="color_sorting_scene_reset_service.py",
        output="screen",
    )

    color_camera_bridge = Node(
        package="ros_gz_image",
        executable="image_bridge",
        arguments=["/sorting_camera/image"],
        output="screen",
    )

    color_block_detector = Node(
        package="robot_sim_project",
        executable="color_block_detector.py",
        output="screen",
    )

    sorting_task_manager = Node(
        package="robot_sim_project",
        executable="sorting_task_manager.py",
        output="screen",
    )

    contact_monitor = Node(
        package="robot_sim_project",
        executable="contact_monitor.py",
        output="screen",
    )

    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name",
            "robot_arm",
            "-topic",
            "robot_description",
            "-x",
            "0",
            "-y",
            "0",
            "-z",
            "0",
        ],
        output="screen",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
        output="screen",
    )

    arm_position_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_position_controller", "--param-file", "/home/qifu/robot_ws/install/robot_sim_project/share/robot_sim_project/config/ros2_controllers.yaml"],
        output="screen",
    )

    gripper_position_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_position_controller", "--param-file", "/home/qifu/robot_ws/install/robot_sim_project/share/robot_sim_project/config/ros2_controllers.yaml"],
        output="screen",
    )

    arm_task_controller = Node(
        package="robot_sim_project",
        executable="arm_task_controller",
        output="screen",
    )

    base_yaw_model_controller = Node(
        package="robot_sim_project",
        executable="base_yaw_model_controller.py",
        output="screen",
    )

    arm_observation_publisher = Node(
        package="robot_sim_project",
        executable="arm_observation_publisher",
        output="screen",
    )

    arm_task_evaluator = Node(
        package="robot_sim_project",
        executable="arm_task_evaluator",
        output="screen",
    )

    start_joint_state_broadcaster = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_entity,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    start_arm_position_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[arm_position_controller_spawner],
        )
    )

    start_gripper_position_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=arm_position_controller_spawner,
            on_exit=[gripper_position_controller_spawner],
        )
    )

    start_arm_task_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=gripper_position_controller_spawner,
            on_exit=[
                arm_task_controller,
                base_yaw_model_controller,
                arm_observation_publisher,
                arm_task_evaluator,
                color_sorting_scene_reset_service,
                color_camera_bridge,
                red_cube_pose_publisher,
                blue_cube_pose_publisher,
                green_cube_pose_publisher,
                color_block_detector,
                sorting_task_manager,
                contact_monitor,
            ],
        )
    )

    return LaunchDescription(
        [
            robot_state_publisher,
            gazebo,
            cube_reset_service,
            spawn_entity,
            start_joint_state_broadcaster,
            start_arm_position_controller,
            start_gripper_position_controller,
            start_arm_task_controller,
        ]
    )
