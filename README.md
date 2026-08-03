# robot-sim-project

ROS 2 C++ robot simulation project on Ubuntu 26.04 + ROS 2 Lyrical.

## Features

- ROS 2 C++ `/cmd_vel` publisher node
- RViz robot arm visualization
- 3-DOF robot arm model
- Simple gripper model
- Joint control using `joint_state_publisher_gui`

## Environment

- Ubuntu 26.04
- ROS 2 Lyrical
- C++
- CMake
- colcon
- RViz

## Build

```bash
cd ~/robot_ws
colcon build --packages-select robot_sim_project
source install/setup.bash

Run Cmd Vel Publisher
ros2 run robot_sim_project cmd_vel_publisher

Run Robot Arm Visualization
ros2 launch robot_sim_project display.launch.py

In RViz:
Fixed Frame: base_link
RobotModel Description Source: File
Description File:
/home/qifu/robot_ws/install/robot_sim_project/share/robot_sim_project/urdf/robot_arm.urdf.xacro

Current Progress
Created ROS 2 workspace
Created C++ control node
Created robot arm URDF/Xacro model
Added third joint and gripper
Verified in RViz

git add README.md
git commit -m "docs: update project readme"
git push

## Run Gazebo Simulation

```bash
cd ~/robot_ws
colcon build --packages-select robot_sim_project
source install/setup.bash
ros2 launch robot_sim_project gazebo.launch.py

Notes:
In VMware, Gazebo uses software rendering with LIBGL_ALWAYS_SOFTWARE=1.
The robot arm can be spawned successfully in Gazebo.
Current model includes visual, collision, and inertial properties.