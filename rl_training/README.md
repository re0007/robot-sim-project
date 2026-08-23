# RL Training

This folder contains the first Python-side reinforcement learning wrapper for the ROS 2 / Gazebo robot arm task.

## Current Scope

The current stage is a smoke-test environment, not a full PPO training setup yet.

It connects to the ROS 2 task interfaces:

- `/arm_task/action`
- `/arm_task/reset`
- `/arm_task/evaluator_reset`
- `/arm_task/observation`
- `/arm_task/reward`
- `/arm_task/done`
- `/arm_task/evaluation`

## Prerequisites

Start Gazebo and the ROS task nodes first:

```bash
cd ~/robot_ws
source install/setup.bash
ros2 launch robot_sim_project gazebo.launch.py
```

In separate terminals or background processes:

```bash
cd ~/robot_ws
source install/setup.bash
ros2 run robot_sim_project arm_task_controller
ros2 run robot_sim_project arm_observation_publisher
ros2 run robot_sim_project arm_task_evaluator
```

## Random Policy Smoke Test

```bash
cd ~/robot_ws/src/robot-sim-project
source /opt/ros/lyrical/setup.bash
source ~/robot_ws/install/setup.bash
python3 rl_training/random_policy_test.py --steps 10
```

Expected result:

- `reset()` returns a 10-dimensional observation.
- Each `step(action)` publishes a 4-dimensional action.
- Each step returns observation, reward, terminated, truncated, and info.

## Dependency Notes

The wrapper supports Gymnasium when installed, but the smoke test can run without Gymnasium.

Current VM check:

- `rclpy`: available
- `numpy`: available
- `gymnasium`: not installed yet
- `stable-baselines3`: not installed yet
- `torch`: not installed yet

The next stage can install Gymnasium / Stable-Baselines3 and add PPO training after the ROS environment wrapper is stable.
