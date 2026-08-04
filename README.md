# robot-sim-project

ROS 2 C++ robot simulation project built on Ubuntu 26.04 and ROS 2 Lyrical.

This project demonstrates a basic robot simulation workflow, including a C++ ROS 2 node, RViz robot arm visualization, automatic joint motion, and Gazebo simulation.


## Video Demo

![Gazebo arm and gripper demo](docs/images/gazebo_arm_gripper_demo.gif)

- [Resume project description](docs/resume_project.md)

## Project Highlights

- Built a ROS 2 C++ robot simulation project from scratch on Ubuntu 26.04.
- Created a 3-DOF robotic arm model with a simple gripper using URDF/Xacro.
- Integrated the robot model with Gazebo Sim using ros2_control and gz_ros2_control.
- Implemented C++ demo nodes to publish arm and gripper position commands.
- Verified robot visualization in RViz and motion control in Gazebo.
- Documented the full build, launch, and demo workflow for reproducibility.

## Learning Outcomes

- ROS 2 package structure and CMake configuration
- C++ node development with rclcpp
- URDF/Xacro robot modeling
- ros2_control controller configuration
- Gazebo simulation launch workflow
- Git and GitHub project documentation

## Features

- ROS 2 C++ `/cmd_vel` publisher node
- C++ automatic joint state demo node
- RViz robot arm visualization
- Gazebo robot arm simulation
- 3-DOF robot arm model
- Simple gripper model
- URDF/Xacro robot description
- Visual, collision, and inertial properties
- Joint control using `joint_state_publisher_gui`
- Gazebo gripper position controller
- Automatic arm and gripper motion demo using C++

## Environment

- Ubuntu 26.04
- ROS 2 Lyrical
- C++
- CMake
- colcon
- RViz
- Gazebo Sim

## Build

```bash
cd ~/robot_ws
colcon build --packages-select robot_sim_project
source install/setup.bash

Run Cmd Vel Publisher
ros2 run robot_sim_project cmd_vel_publisher

Run Robot Arm Visualization
cd ~/robot_ws
source install/setup.bash
ros2 launch robot_sim_project display.launch.py

In RViz, use the joint sliders from joint_state_publisher_gui to move the robot arm.
Recommended RViz settings:
Fixed Frame: base_link
RobotModel Description Source: File
Description File:
/home/qifu/robot_ws/install/robot_sim_project/share/robot_sim_project/urdf/robot_arm.urdf.xacro

Run Automatic Joint Demo
Terminal 1:
cd ~/robot_ws
source install/setup.bash
ros2 run robot_sim_project joint_demo_publisher

Terminal 2:
cd ~/robot_ws
source install/setup.bash
ros2 launch robot_sim_project view_only.launch.py
## The robot arm will move automatically in RViz using published /joint_states.

Run Gazebo Simulation
cd ~/robot_ws
source install/setup.bash
ros2 launch robot_sim_project gazebo.launch.py
In VMware, Gazebo may need software rendering. This project sets:
LIBGL_ALWAYS_SOFTWARE=1
## inside the Gazebo launch file to improve compatibility with VMware graphics.
Project Structure
robot-sim-project/
├── README.md
└── robot_sim_project/
    ├── CMakeLists.txt
    ├── package.xml
    ├── launch/
    │   ├── display.launch.py
    │   ├── gazebo.launch.py
    │   └── view_only.launch.py
    ├── src/
    │   ├── cmd_vel_publisher.cpp
    │   └── joint_demo_publisher.cpp
    └── urdf/
        └── robot_arm.urdf.xacro

Current Progress
Created ROS 2 workspace
Created ROS 2 C++ package
Created /cmd_vel publisher node
Created robot arm URDF/Xacro model
Added third joint
Added simple gripper
Added visual, collision, and inertial properties
Verified robot model in RViz
Verified robot arm spawn in Gazebo
Added automatic joint motion demo

Next Goals
Add Gazebo joint control
Add ros2_control configuration
Add trajectory or position controller
Improve robot arm model appearance
Add project screenshots or demo GIF

## Run Gazebo Automatic Arm Demo

Terminal 1:

```bash
cd ~/robot_ws
source install/setup.bash
ros2 launch robot_sim_project gazebo.launch.py

Terminal 2:

cd ~/robot_ws
source install/setup.bash
ros2 run robot_sim_project gazebo_arm_demo

## The C++ node publishes position commands to `/arm_position_controller/commands` and `/gripper_position_controller/commands`, making the robot arm move and the gripper open/close automatically in Gazebo.