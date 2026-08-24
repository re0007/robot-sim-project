# robot-sim-project

ROS 2 C++ robotic arm simulation project with Gazebo, ros2_control, and a minimal reinforcement-learning pipeline.

This project started as a ROS 2 C++ robot-arm simulation and has been extended into a small embodied-AI / RL engineering prototype. It includes a 3-DOF arm with a simple gripper, a Gazebo table-and-cube task scene, a first-pass RGB color-sorting scene with red / blue / green cubes and baskets, ROS 2 task interfaces for action / reset / observation / reward / done, Python Gymnasium-style environment wrappers, and a Stable-Baselines3 PPO smoke test.

> Current RL status: the PPO run is a pipeline validation smoke test, not a converged grasping policy.

## Demos

### RGB Color Sorting Demo

![RGB color sorting demo](docs/images/color_sorting_demo.gif)

[Open the WebM recording](docs/images/color_sorting_demo.webm)

This demo shows the current embodied-AI control framework: a top-down RGB camera detects red / blue / green cubes, the task manager selects each color, the arm approaches and closes the gripper, the assisted grasp constraint carries the cube to the matching color basket, releases it, and resets for the next target.

Note: the current grasp is an engineering assisted constraint for framework validation, not a final contact-physics grasp. The next hardening step is to replace it with Gazebo contact sensors or fixed-joint attachment logic.

## Project Highlights

- Built a ROS 2 C++ robot arm simulation project from scratch on Ubuntu 26.04 and ROS 2 Lyrical.
- Modeled a 3-DOF robotic arm and simple gripper using URDF/Xacro, including visual, collision, inertial, and ros2_control configuration.
- Integrated Gazebo Sim, gz_ros2_control, joint state broadcaster, arm position controller, and gripper position controller.
- Added a Gazebo task scene with `task_table` and `target_cube` as the base for manipulation/RL experiments.
- Added a first-pass color sorting scene with red / blue / green cubes, matching baskets, a top-down RGB camera, and OpenCV HSV color detection.
- Implemented ROS 2 task interfaces for action, arm reset, cube reset, observation, reward, done, success, and evaluation metrics.
- Wrapped the ROS task interfaces in a Python Gymnasium-style environment with `reset()` and `step(action)`.
- Added a color-sorting task manager and engineering grasp constraint node for framework-level sorting demos.
- Added a deterministic scripted-demo evaluation report for repeatable pinch and lift-hold checks.
- Ran a Stable-Baselines3 PPO smoke test using CPU PyTorch and saved the model/output artifacts.
- Documented build, launch, debugging, RL pipeline, and resume-facing project descriptions.

## System Architecture

```mermaid
flowchart LR
  A[Python RL Script] -->|4D action| B[/arm_task/action/]
  B --> C[arm_task_controller]
  C -->|joint commands| D[ros2_control controllers]
  D --> E[Gazebo robot arm]
  E -->|joint states| F[/joint_states/]
  F --> G[arm_observation_publisher]
  G -->|20D observation| H[/arm_task/observation/]
  H --> I[arm_task_evaluator]
  B --> I
  I --> J[/arm_task/reward/]
  I --> K[/arm_task/done/]
  I --> L[/arm_task/evaluation/]
  H --> A
  J --> A
  K --> A
  A -->|reset episode| M[/arm_task/reset_cube/]
  M -->|Gazebo set_pose| N[Gazebo target_cube]
```

More detail:

- [RL pipeline notes](docs/rl_pipeline.md)
- [Resume project description](docs/resume_project.md)
- [Interview guide](docs/interview_guide.md)
- [今日开发日志 2026-08-23](docs/今日开发日志_2026-08-23.md)
- [三色视觉分拣阶段记录](docs/三色视觉分拣阶段记录.md)
- [RL training notes](rl_training/README.md)

## Environment

- Ubuntu 26.04
- ROS 2 Lyrical
- C++ / rclcpp
- Python / rclpy
- CMake / colcon
- RViz
- Gazebo Sim
- ros2_control / gz_ros2_control
- Gymnasium
- Stable-Baselines3
- PyTorch CPU

## Build

```bash
cd ~/robot_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-select robot_sim_project
source install/setup.bash
```

## Run Gazebo Task Scene

Start Gazebo in the Ubuntu VMware desktop terminal:

```bash
cd ~/robot_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch robot_sim_project gazebo.launch.py
```

The launch file starts `pick_place_world.sdf`, which includes `ground_plane`, `task_table`, `target_cube`, and `robot_arm`. It also starts `gazebo_named_pose_publisher.py` for named Gazebo entity pose feedback, `cube_reset_service.py` for deterministic cube resets, and starts `arm_task_controller`, `arm_observation_publisher`, and `arm_task_evaluator` after the ros2_control controllers are loaded. This makes the Gazebo task scene and the Python RL environment usable from a single launch command.

The same launch also starts the first-pass color sorting framework: a Gazebo RGB camera bridge, `color_block_detector.py`, `sorting_task_manager.py`, `grasp_constraint_node.py`, and `/color_sorting/reset_scene` for resetting the red / blue / green cubes.

VMware note: the launch file sets `LIBGL_ALWAYS_SOFTWARE=1` for Gazebo rendering compatibility.

## Run ROS Task Nodes

Use separate terminals after Gazebo is running. `arm_task_controller` is started by `gazebo.launch.py`; run it manually only if you launched Gazebo another way.

Observation publisher:

```bash
cd ~/robot_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 run robot_sim_project arm_observation_publisher
```

Task evaluator:

```bash
cd ~/robot_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 run robot_sim_project arm_task_evaluator
```

## RL Task Interfaces

### Action

```text
/arm_task/action
type: std_msgs/msg/Float64MultiArray
data: [shoulder_delta, elbow_delta, wrist_delta, gripper_delta]
range: each value is clipped to [-1.0, 1.0]
```

Example:

```bash
ros2 topic pub --once /arm_task/action std_msgs/msg/Float64MultiArray "{data: [1.0, -1.0, 1.0, 1.0]}"
```

### Reset

```text
/arm_task/reset
type: std_srvs/srv/Trigger
role: reset arm joint commands to the home command

/arm_task/reset_cube
type: std_srvs/srv/Trigger
role: reset target_cube to the default Gazebo pose
```

```bash
ros2 service call /arm_task/reset std_srvs/srv/Trigger "{}"
ros2 service call /arm_task/reset_cube std_srvs/srv/Trigger "{}"
```

`/arm_task/reset_cube` is provided by `cube_reset_service.py`. It calls Gazebo's `/world/pick_place_world/set_pose` service and restores `target_cube` to `(0.65, 0.0, 1.00)` with identity orientation. `ArmGazeboEnv.reset()` calls this service when it is available, then resets the arm command and evaluator state.

The task table surface is set near `z=0.96`, and the cube center is set to `z=1.00`. The gripper finger origins are narrowed so the open fingers can surround the 8 cm cube while the closed fingers can make physical contact.

The controller resets the gripper to the fully open `0.04` command and uses a larger gripper action scale, so the scripted demo visibly transitions from open fingers to a close command during the grasp phase.

The arm reset command uses a task-oriented home pose `[shoulder=-0.52, elbow=1.16, wrist=1.37, gripper=0.04]`, placing the approximate end effector near the table-top cube area with the gripper open instead of the earlier upright demo pose.

### Observation

```text
/arm_task/observation
type: std_msgs/msg/Float64MultiArray
shape: 20
```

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
  right_finger_vel,
  end_effector_x,
  end_effector_y,
  end_effector_z,
  target_cube_x,
  target_cube_y,
  target_cube_z,
  ee_to_cube_x,
  ee_to_cube_y,
  ee_to_cube_z,
  ee_to_cube_distance
]
```

### Reward / Done

Published topics:

- `/arm_task/reward` (`std_msgs/msg/Float64`)
- `/arm_task/done` (`std_msgs/msg/Bool`)
- `/arm_task/success` (`std_msgs/msg/Bool`)
- `/arm_task/evaluation` (`std_msgs/msg/Float64MultiArray`)

Evaluation vector:

```text
[reward, task_distance, velocity_norm, gripper_opening, gripper_closed,
 proximity_reward, gripper_close_reward, cube_lift_height, lift_reward,
 velocity_penalty, success, done, step_count]
```

Current smoke-test reward:

```text
reward =
  -end_effector_to_cube_distance
  + proximity_reward
  + gripper_close_reward
  + lift_reward
  - velocity_penalty
  + success_reward_if_done
```

Current target cube position source:

```text
Gazebo /world/pick_place_world/pose/info
parsed by gazebo_named_pose_publisher.py using entity name "target_cube"
published to ROS as /arm_task/target_cube_pose
```

Implementation note: the current VM does not expose Gazebo Transport C++ development headers, so the first named-pose bridge is a Python ROS 2 node that parses `gz topic -e` output and keeps the entity name. The cube reset service similarly calls `gz service` from Python instead of linking Gazebo Transport C++ directly. This removes the previous pose-index assumption and adds deterministic episode reset while avoiding extra system dependencies.

## Run Python RL Smoke Test

Random policy:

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

## Run Scripted Grasp Demo

This deterministic demo is a visual sanity check, not a learned policy. It resets the episode to a pre-grasp pose, closes the gripper, then uses an assisted Gazebo pose update to lift the cube with the gripper and hold it above the table while printing reward/evaluation metrics.

```bash
cd ~/robot_ws/src/robot-sim-project
source /opt/ros/lyrical/setup.bash
source ~/robot_ws/install/setup.bash
python3 rl_training/scripted_grasp_demo.py
```

The default `lift_hold` profile is intended for the next screen recording. Its lift-and-hold segment uses `gz service /world/pick_place_world/set_pose` to keep the cube visually attached after the gripper reaches the grasp-like success condition. It also keeps the cube attached during a final hold segment and pauses Gazebo at the end so the recording freezes on the held cube. This is an explicit demo aid until the project adds contact-aware grasp constraints or sensors.

The default per-action wait is `0.5` seconds so the motion is easier to see in a recording.

Use the close-only grasp demo with:

```bash
python3 rl_training/scripted_grasp_demo.py --profile pinch
```

Use the older retreat-and-approach arc with:

```bash
python3 rl_training/scripted_grasp_demo.py --profile wide
```

Sample output:

```text
rl_training/scripted_grasp_demo_output.txt
```

## Run Scripted Demo Evaluation

Run this after Gazebo is already open. It executes the close-only `pinch` profile and the assisted `lift_hold` profile, then writes reproducible Markdown and JSON summaries.

```bash
cd ~/robot_ws/src/robot-sim-project
source /opt/ros/lyrical/setup.bash
source ~/robot_ws/install/setup.bash
python3 rl_training/evaluate_scripted_demo.py --profiles pinch lift_hold
```

Generated artifacts:

```text
rl_training/scripted_demo_eval_report.md
rl_training/scripted_demo_eval_report.json
```

The report checks gripper closure, end-effector distance to the cube, lift height, and whether the cube remains lifted at the final `lift_hold` frame. The `lift_hold` profile is still an assisted visual demo, not a contact-physics grasp proof.

## Run PPO Smoke Test

Activate the RL virtual environment:

```bash
source ~/robot_ws/rl_venv/bin/activate
```

Train a short PPO smoke-test policy:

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

Generated artifacts:

```text
rl_training/models/ppo_arm_task_smoke.zip
rl_training/ppo_smoke_train_output.txt
rl_training/ppo_smoke_eval_output.txt
```

## Run Color Sorting Framework Smoke Demo

Start Gazebo first, then run:

```bash
cd ~/robot_ws/src/robot-sim-project
source /opt/ros/lyrical/setup.bash
source ~/robot_ws/install/setup.bash
python3 rl_training/scripted_color_sort_demo.py
```

This scripted smoke demo uses `ColorSortingGazeboEnv` and the new `/color_sorting/*` topics to exercise the red / blue / green sorting framework. The first version uses HSV color detection and an engineering Gazebo pose constraint for attach/release. It proves the perception-task-control-RL framework, not final contact-physical grasping.

## Project Structure

```text
robot-sim-project/
├── README.md
├── docs/
│   ├── images/
│   ├── interview_guide.md
│   ├── resume_project.md
│   └── rl_pipeline.md
├── rl_training/
│   ├── arm_gazebo_env.py
│   ├── color_sorting_gazebo_env.py
│   ├── evaluate_policy.py
│   ├── evaluate_scripted_demo.py
│   ├── random_policy_test.py
│   ├── scripted_color_sort_demo.py
│   ├── scripted_demo_eval_report.md
│   ├── scripted_demo_eval_report.json
│   ├── scripted_grasp_demo.py
│   ├── train_ppo.py
│   └── models/
└── robot_sim_project/
    ├── CMakeLists.txt
    ├── config/
    ├── launch/
    ├── src/
    ├── urdf/
    └── worlds/
```

## Current Limitations

- The arm model is intentionally simple and has only 3 DOF plus a simple gripper.
- The reward now includes distance, proximity, gripper-closing, lift, and velocity terms. The success flag requires either lift or a grasp-like condition: close enough to the cube with a mostly closed gripper.
- The scripted lift-and-hold recording demo uses Gazebo pose updates to keep the cube attached after grasp success; it is a visual engineering demo, not a contact-physics proof.
- The recording demo pauses Gazebo at the final held pose; the next script run unpauses the world automatically.
- Episode reset restores the arm command and target cube pose, but does not yet randomize cube placement or reset every physical velocity term explicitly.
- The controller joint command limits were widened within the URDF joint limits to support the task-oriented home pose; this is still a simple position-command interface, not a full motion planner.
- The PPO result is a smoke test, not a trained manipulation policy.
- Future work should replace the Python text parser with a native Gazebo Transport subscriber when Gazebo C++ development headers are available, and replace the assisted lift demo with true contact-aware grasp success logic.
