# robot-sim-project

ROS 2 C++ robot simulation project built on Ubuntu 26.04 and ROS 2 Lyrical.

This project demonstrates a basic robot simulation workflow, including a C++ ROS 2 node, RViz robot arm visualization, automatic joint motion, and Gazebo simulation.


## Video Demo

![Gazebo arm and gripper demo](docs/images/gazebo_arm_gripper_demo.gif)

## Stage 2 Task Control Demo

![RL-oriented task controller demo](docs/images/stage2_arm_task_controller_demo.gif)

This demo shows the robot arm running in the Gazebo table-and-cube task scene while receiving normalized action commands through the `/arm_task/action` interface.

- [Resume project description](docs/resume_project.md)

## Project Highlights

- Built a ROS 2 C++ robot simulation project from scratch on Ubuntu 26.04.
- Created a 3-DOF robotic arm model with a simple gripper using URDF/Xacro.
- Integrated the robot model with Gazebo Sim using ros2_control and gz_ros2_control.
- Added a Gazebo task scene with a table and target cube as the base for future manipulation and reinforcement learning work.
- Added an RL-oriented task control interface with action, commanded-state, and reset APIs.
- Added a low-dimensional observation publisher for future reinforcement learning environments.
- Added a task evaluator that publishes reward, done, success, and evaluation metrics.
- Added a Python RL environment wrapper with `reset()` and `step(action)` for random-policy smoke tests.
- Added a short PPO smoke-test training pipeline using Stable-Baselines3 and CPU PyTorch.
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
- Gazebo table-and-cube task scene
- RL-oriented task action topic and reset service
- Low-dimensional `/arm_task/observation` topic
- Reward and done topics for RL-style episode evaluation
- Python RL environment wrapper in `rl_training/`
- PPO smoke-test training and evaluation scripts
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
## This launch file starts a pick_place_world scene with ground plane, task_table,
## target_cube, and robot_arm entities.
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
    ├── worlds/
    │   └── pick_place_world.sdf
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
Added Gazebo table and target cube task scene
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

## Run RL-Oriented Task Controller

Terminal 1:

```bash
cd ~/robot_ws
source install/setup.bash
ros2 launch robot_sim_project gazebo.launch.py
```

Terminal 2:

```bash
cd ~/robot_ws
source install/setup.bash
ros2 run robot_sim_project arm_task_controller
```

The task controller exposes a small action interface for future Gymnasium / reinforcement learning integration:

- `/arm_task/action` (`std_msgs/msg/Float64MultiArray`): 4 normalized action deltas `[shoulder, elbow, wrist, gripper]`
- `/arm_task/commanded_state` (`std_msgs/msg/Float64MultiArray`): current commanded `[shoulder, elbow, wrist, gripper]`
- `/arm_task/reset` (`std_srvs/srv/Trigger`): reset the arm and gripper command to the home pose

Example action command:

```bash
ros2 topic pub --once /arm_task/action std_msgs/msg/Float64MultiArray "{data: [1.0, -1.0, 1.0, 1.0]}"
```

Example reset command:

```bash
ros2 service call /arm_task/reset std_srvs/srv/Trigger "{}"
```

## Run Task Observation Publisher

Terminal 3:

```bash
cd ~/robot_ws
source install/setup.bash
ros2 run robot_sim_project arm_observation_publisher
```

The observation publisher subscribes to `/joint_states` and publishes a 10-dimensional low-dimensional state vector on `/arm_task/observation`.

Observation order:

```text
[
  shoulder_pos,
  elbow_pos,
  wrist_pos,
  left_finger_pos,
  right_finger_pos,
  shoulder_vel,
  elbow_vel,
  wrist_vel,
  left_finger_vel,
  right_finger_vel
]
```

Example observation command:

```bash
ros2 topic echo --once /arm_task/observation
```

## Run Task Evaluator

Terminal 4:

```bash
cd ~/robot_ws
source install/setup.bash
ros2 run robot_sim_project arm_task_evaluator
```

The evaluator subscribes to `/arm_task/observation` and publishes the first reward / done interface for future reinforcement learning experiments.

Published topics:

- `/arm_task/reward` (`std_msgs/msg/Float64`): scalar reward
- `/arm_task/done` (`std_msgs/msg/Bool`): episode termination flag
- `/arm_task/success` (`std_msgs/msg/Bool`): success flag
- `/arm_task/evaluation` (`std_msgs/msg/Float64MultiArray`): `[reward, pose_distance, velocity_norm, success, done, step_count]`

Reset service:

- `/arm_task/evaluator_reset` (`std_srvs/srv/Trigger`): reset evaluator episode step count

Current reward design:

```text
reward = -distance_to_target_pose - 0.01 * velocity_norm
```

The current target pose is:

```text
[shoulder, elbow, wrist, left_finger, right_finger]
= [0.35, -0.45, 0.25, 0.025, 0.025]
```

The evaluator sets `done=true` when either:

- the pose distance is below the success threshold
- the number of received `/arm_task/action` messages reaches the maximum episode step count

Example commands:

```bash
ros2 topic echo --once /arm_task/reward
ros2 topic echo --once /arm_task/done
ros2 topic echo --once /arm_task/evaluation
ros2 service call /arm_task/evaluator_reset std_srvs/srv/Trigger "{}"
```

## Run Python RL Environment Smoke Test

The first Python-side environment wrapper is located in:

```text
rl_training/arm_gazebo_env.py
```

It provides:

- `reset()`: calls `/arm_task/reset` and `/arm_task/evaluator_reset`, then returns the latest observation
- `step(action)`: publishes to `/arm_task/action`, then returns observation, reward, terminated, truncated, and info

Run the random-policy smoke test after Gazebo and the three task nodes are running:

```bash
cd ~/robot_ws/src/robot-sim-project
source /opt/ros/lyrical/setup.bash
source ~/robot_ws/install/setup.bash
python3 rl_training/random_policy_test.py --steps 10
```

Sample output:

```text
rl_training/random_policy_sample_output.txt
```

Current dependency status:

- `rclpy`: available
- `numpy`: available
- `gymnasium`: installed in `~/robot_ws/rl_venv`
- `stable-baselines3`: installed in `~/robot_ws/rl_venv`
- `torch`: installed as CPU-only PyTorch in `~/robot_ws/rl_venv`

## Run PPO Smoke Test

The PPO smoke-test scripts are:

```text
rl_training/train_ppo.py
rl_training/evaluate_policy.py
```

Activate the RL virtual environment:

```bash
source ~/robot_ws/rl_venv/bin/activate
```

Train a very short PPO smoke-test policy:

```bash
cd ~/robot_ws/src/robot-sim-project
source /opt/ros/lyrical/setup.bash
source ~/robot_ws/install/setup.bash
python rl_training/train_ppo.py --total-timesteps 32
```

Evaluate the saved policy:

```bash
python rl_training/evaluate_policy.py --model-path rl_training/models/ppo_arm_task_smoke.zip --steps 5
```

Generated smoke-test artifacts:

```text
rl_training/models/ppo_arm_task_smoke.zip
rl_training/ppo_smoke_train_output.txt
rl_training/ppo_smoke_eval_output.txt
```

This is a pipeline validation run, not a converged manipulation policy.
