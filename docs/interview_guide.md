# Interview Guide

This guide is written for explaining the project in robotics / embodied AI / reinforcement learning interviews.

## 30-Second Pitch

I built a ROS 2 C++ robotic arm simulation project and extended it into a minimal reinforcement-learning task pipeline. The project includes a URDF/Xacro 3-DOF arm with a simple gripper, Gazebo Sim integration through ros2_control and gz_ros2_control, a table-and-cube task scene, ROS 2 nodes for action / observation / reward / done, and a Python Gymnasium-style environment wrapper. I also ran a Stable-Baselines3 PPO smoke test to verify that the end-to-end training interface works.

## What I Personally Implemented

- ROS 2 package structure, CMake configuration, and launch workflow.
- URDF/Xacro model for the arm and gripper.
- Gazebo Sim scene and ros2_control integration.
- C++ task controller for bounded joint/gripper actions.
- C++ observation publisher based on `/joint_states`.
- C++ evaluator for reward, done, success, and episode step count.
- Python environment wrapper with `reset()` and `step(action)`.
- Random policy and PPO smoke-test scripts.
- GitHub README, GIF demos, and reproducible run instructions.

## How The RL Loop Works

1. Python produces a 4D action.
2. `/arm_task/action` sends the action to the C++ task controller.
3. The task controller publishes joint commands to ros2_control controllers.
4. Gazebo updates the simulated robot.
5. `/joint_states` is converted into `/arm_task/observation`.
6. The evaluator computes reward and done.
7. Python receives observation, reward, done, and info from `step(action)`.

## What Is Strong About The Project

- It is end-to-end: model, simulation, control, task interface, Python RL wrapper, and PPO smoke test.
- It uses standard robotics tools: ROS 2, Gazebo, URDF/Xacro, ros2_control, C++, rclpy.
- It has reproducible commands and GitHub artifacts.
- It shows engineering progression from a simple simulation to an RL-ready interface.
- It is honest about scope and limitations.

## Current Limitations

- The robot model is simple and only has 3 DOF.
- The current reward is based on target joint pose, not actual cube grasping.
- The PPO run is a smoke test, not a converged policy.
- The current task does not yet include cube pose or end-effector pose in observation.
- The current visual behavior can still produce unnatural arm postures, so further task/reset tuning is needed before recording the next showcase video.

## How I Would Improve It Next

1. Add cube pose observation from Gazebo.
2. Compute end-effector pose.
3. Replace target-joint reward with end-effector-to-cube distance reward.
4. Improve the arm home pose and joint limits for more natural task behavior.
5. Add a proper reset for cube and arm episode state.
6. Train PPO longer and compare random policy vs trained policy.
7. Record a cleaner task video once the behavior is visually meaningful.

## Safe Resume Wording

Use wording like:

```text
Built a ROS 2 C++ robotic arm simulation and extended it with a minimal RL task interface, including action, reset, observation, reward, done, a Python Gymnasium-style wrapper, and a Stable-Baselines3 PPO smoke test.
```

Avoid wording like:

```text
Trained a robotic arm to autonomously grasp objects with reinforcement learning.
```

The first sentence is accurate. The second overstates the current project.
