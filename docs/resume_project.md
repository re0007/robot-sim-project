# Resume Project Description

## Project Name

ROS 2 C++ Robot Arm Simulation Project

## Chinese Version

ROS 2 C++ 机械臂仿真项目

基于 Ubuntu 26.04 和 ROS 2 Lyrical 搭建机械臂仿真系统，使用 C++ 开发控制节点，完成 3 自由度机械臂与夹爪的 URDF/Xacro 建模，并集成 ros2_control、gz_ros2_control 与 Gazebo Sim，实现机械臂关节运动和夹爪开合控制。项目包含 RViz 可视化、Gazebo 物理仿真、自动演示节点、GitHub 文档与动图展示，具备完整的构建、运行和复现实验流程。

## Resume Bullet Points

- 基于 Ubuntu 26.04 + ROS 2 Lyrical 搭建 C++ 机械臂仿真项目，完成 ROS 2 工作空间、功能包、CMake 与 colcon 构建配置。
- 使用 URDF/Xacro 构建 3 自由度机械臂及夹爪模型，配置 visual、collision、inertial 属性，并在 RViz 与 Gazebo Sim 中完成可视化验证。
- 集成 ros2_control 与 gz_ros2_control，配置关节状态广播器、机械臂位置控制器和夹爪位置控制器，实现仿真环境下的关节控制。
- 编写 C++ 自动演示节点，向控制器话题发布关节位置指令，实现机械臂周期摆动与夹爪微小开合动作。
- 使用 Git/GitHub 管理项目版本，完善 README、运行说明、截图和 GIF 动图展示，提高项目可复现性和展示效果。

## English Version

Built a ROS 2 C++ robotic arm simulation project on Ubuntu 26.04 and ROS 2 Lyrical. The project includes a 3-DOF robotic arm and gripper model using URDF/Xacro, Gazebo Sim integration with ros2_control and gz_ros2_control, and C++ demo nodes for automatic arm and gripper motion control. The system supports RViz visualization, Gazebo simulation, reproducible launch workflows, and GitHub documentation with screenshots and GIF demo.

## English Resume Bullet Points

- Built a ROS 2 C++ robot arm simulation project on Ubuntu 26.04 with colcon and CMake.
- Created a 3-DOF robotic arm and gripper model using URDF/Xacro, including visual, collision, and inertial properties.
- Integrated ros2_control and gz_ros2_control with Gazebo Sim for joint position control.
- Implemented a C++ demo node to publish automatic arm and gripper position commands.
- Documented the full build, launch, and demo workflow with README instructions, screenshots, and GIF demo.
