# Resume Project Description

## Project Name

ROS 2 C++ Robot Arm Simulation Project

## Chinese Version

ROS 2 C++ 机械臂仿真与强化学习接口项目

基于 Ubuntu 26.04 和 ROS 2 Lyrical 搭建机械臂仿真系统，使用 C++ 开发控制与任务接口节点，完成 3 自由度机械臂与夹爪的 URDF/Xacro 建模，并集成 ros2_control、gz_ros2_control 与 Gazebo Sim，实现机械臂关节控制、桌面方块任务场景和可复现仿真流程。在此基础上，进一步封装 action、reset、observation、reward、done 等强化学习任务接口，并使用 Python 构建 Gymnasium 风格环境，跑通 Stable-Baselines3 PPO smoke test，验证从 ROS 2/Gazebo 到 Python RL 训练脚本的最小闭环。

## Resume Bullet Points

- 基于 Ubuntu 26.04 + ROS 2 Lyrical 搭建 C++ 机械臂仿真项目，完成 ROS 2 工作空间、功能包、CMake 与 colcon 构建配置。
- 使用 URDF/Xacro 构建 3 自由度机械臂及夹爪模型，配置 visual、collision、inertial 属性，并在 RViz 与 Gazebo Sim 中完成可视化验证。
- 集成 ros2_control 与 gz_ros2_control，配置关节状态广播器、机械臂位置控制器和夹爪位置控制器，实现仿真环境下的关节控制。
- 构建 Gazebo 桌面方块任务场景，并编写 C++ 任务节点，提供 /arm_task/action、/arm_task/reset、/arm_task/observation、/arm_task/reward、/arm_task/done 等 RL 风格接口。
- 使用 Python/rclpy 封装 Gymnasium 风格环境，实现 reset() 与 step(action) 调用，并跑通随机策略测试。
- 集成 Stable-Baselines3 与 CPU PyTorch，完成 PPO smoke test 训练、模型保存与加载评估，验证 ROS 2/Gazebo 到 RL 训练脚本的最小闭环。
- 使用 Git/GitHub 管理项目版本，完善 README、架构说明、运行说明、截图/GIF 和训练输出记录，提高项目可复现性和展示效果。

## English Version

Built a ROS 2 C++ robotic arm simulation and reinforcement-learning interface project on Ubuntu 26.04 and ROS 2 Lyrical. The project includes a 3-DOF robotic arm and gripper model using URDF/Xacro, Gazebo Sim integration with ros2_control and gz_ros2_control, a table-and-cube task scene, and C++ task nodes for action, reset, observation, reward, and done interfaces. A Python Gymnasium-style wrapper connects the ROS 2/Gazebo task to random-policy tests and a Stable-Baselines3 PPO smoke test, validating the minimum end-to-end RL training pipeline.

## English Resume Bullet Points

- Built a ROS 2 C++ robot arm simulation project on Ubuntu 26.04 with colcon and CMake.
- Created a 3-DOF robotic arm and gripper model using URDF/Xacro, including visual, collision, and inertial properties.
- Integrated ros2_control and gz_ros2_control with Gazebo Sim for joint position control.
- Added a Gazebo table-and-cube task scene and C++ RL-style task nodes for action, reset, observation, reward, done, success, and evaluation metrics.
- Implemented a Python Gymnasium-style environment wrapper with reset() and step(action), using ROS 2 topics/services through rclpy.
- Ran a Stable-Baselines3 PPO smoke test with CPU PyTorch, including model save/load and evaluation outputs.
- Documented the full build, launch, RL pipeline, demo workflow, architecture notes, and resume-facing project description on GitHub.
