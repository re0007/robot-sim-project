# RL Pipeline Notes

This document summarizes the current reinforcement-learning pipeline for the ROS 2 / Gazebo robot arm project.

## Goal

Build a minimal but end-to-end RL workflow:

```text
Python policy -> ROS action -> Gazebo control -> observation -> reward/done -> Python step()
```

The current goal is not to train a strong grasping policy yet. The goal is to prove that the engineering interfaces are connected and reproducible.

The next framework target is color sorting: use a Gazebo RGB camera and OpenCV HSV detection to identify red / blue / green cubes, then route each cube to the matching basket while preserving a Gymnasium-style low-level action interface for local RL control.

## ROS 2 Nodes

### `arm_task_controller`

Input:

```text
/arm_task/action
```

Output:

```text
/arm_position_controller/commands
/gripper_position_controller/commands
/arm_task/commanded_state
```

Service:

```text
/arm_task/reset
```

Role:

Converts a 4D normalized action into bounded joint and gripper commands.
`/arm_task/reset` restores the commanded arm state to a task-oriented home pose:

```text
[shoulder=-0.52, elbow=1.16, wrist=1.37, gripper=0.04]
```

This places the approximate end effector near the table-top cube area instead of the old upright demo pose.

### `cube_reset_service`

Service:

```text
/arm_task/reset_cube
```

Role:

Restores `target_cube` to the default Gazebo pose at the start of an episode:

```text
[x=0.65, y=0.0, z=1.00, orientation=identity]
```

Implementation:

```text
cube_reset_service.py -> gz service /world/pick_place_world/set_pose
```

### `arm_observation_publisher`

Input:

```text
/joint_states
```

Output:

```text
/arm_task/observation
```

Role:

Publishes a fixed-order 20D observation vector containing joint positions, joint velocities, approximate end-effector position, named live target cube position from Gazebo, end-effector-to-cube vector, and end-effector-to-cube distance.

### `arm_task_evaluator`

Input:

```text
/arm_task/observation
/arm_task/action
```

Output:

```text
/arm_task/reward
/arm_task/done
/arm_task/success
/arm_task/evaluation
```

Service:

```text
/arm_task/evaluator_reset
```

Role:

Computes reward/done using task-space distance, gripper state, cube lift height, and velocity from the 20D observation. It counts episode steps from received actions, not from high-frequency observations. `success` is true when the cube is lifted or when the end effector is close enough to the cube with the gripper mostly closed.

Current reward:

```text
reward =
  -end_effector_to_cube_distance
  + proximity_reward
  + gripper_close_reward
  + lift_reward
  - velocity_penalty
  + success_reward_if_done
```

The evaluator publishes these metrics:

```text
[reward, task_distance, velocity_norm, gripper_opening, gripper_closed,
 proximity_reward, gripper_close_reward, cube_lift_height, lift_reward,
 velocity_penalty, success, done, step_count]
```

## Python Environment

File:

```text
rl_training/arm_gazebo_env.py
```

Core methods:

```text
reset()
step(action)
close()
```

`reset()` calls:

```text
/arm_task/reset_cube
/arm_task/reset
/arm_task/evaluator_reset
```

`/arm_task/reset_cube` is optional in the Python wrapper for compatibility with older manual launch sessions. The normal Gazebo launch starts it automatically, so regular training episodes reset both the cube pose and arm command state.

`step(action)` publishes:

```text
/arm_task/action
```

Then reads:

```text
/arm_task/observation
/arm_task/reward
/arm_task/done
/arm_task/evaluation
```

## Color Sorting Framework

Files:

```text
robot_sim_project/scripts/color_block_detector.py
robot_sim_project/scripts/sorting_task_manager.py
robot_sim_project/scripts/grasp_constraint_node.py
robot_sim_project/scripts/color_sorting_scene_reset_service.py
rl_training/color_sorting_gazebo_env.py
rl_training/scripted_color_sort_demo.py
```

Role:

Adds a first-pass embodied-AI sorting stack on top of the existing arm task. Gazebo provides red / blue / green cubes, matching baskets, and a top-down RGB camera. `ros_gz_image` bridges the camera to ROS, `color_block_detector.py` publishes HSV-based detections, `sorting_task_manager.py` publishes the active color target and task stage, and `grasp_constraint_node.py` provides an explicit engineering attach/release constraint.

Color sorting topics:

```text
/color_sorting/detections
/color_sorting/detections_json
/color_sorting/active_target
/color_sorting/state
/color_sorting/grasp_constraint_state
```

`ColorSortingGazeboEnv` composes a 46D observation from the original 20D arm observation plus block pose, basket pose, color one-hot, stage one-hot, task vectors, and completed flags. Actions remain the same 4D `/arm_task/action` command.

## Scripted Grasp Demo

File:

```text
rl_training/scripted_grasp_demo.py
```

Role:

Runs a deterministic sequence through the same `ArmGazeboEnv` wrapper. The default `lift_hold` profile is a grasp-and-lift visual sanity check:

```text
reset pre-grasp pose -> hold alignment -> close gripper actions -> assisted cube lift -> hold
```

The close-only grasp demo is available with `--profile pinch`, and the older wider approach arc is still available with `--profile wide`. The script prints per-step action, reward, end-effector height, cube height, task distance, gripper opening / closed ratio, success, and done. This is intended as a repeatable visual sanity check before recording a stronger demo video; it is not a trained policy.

For `lift_hold`, once the evaluator reports a grasp-like success condition, the script records the cube-to-end-effector offset and repeatedly calls Gazebo's `set_pose` service while the arm lifts and holds. It continues the assisted attachment during a final hold segment, then pauses Gazebo so screen recordings end on the held-cube pose. This is an explicit assisted-attachment demo path until contact sensors or a real fixed grasp constraint are implemented.

The script defaults to `--settle-time 0.5` so the motion is slower and easier to see in screen recordings.

Saved sample output:

```text
rl_training/scripted_grasp_demo_output.txt
```

## Scripted Demo Evaluation

File:

```text
rl_training/evaluate_scripted_demo.py
```

Role:

Runs deterministic scripted profiles through `ArmGazeboEnv` and records repeatable task metrics. The default command evaluates:

```text
pinch
lift_hold
```

Command:

```bash
cd ~/robot_ws/src/robot-sim-project
source /opt/ros/lyrical/setup.bash
source ~/robot_ws/install/setup.bash
python3 rl_training/evaluate_scripted_demo.py --profiles pinch lift_hold
```

Saved reports:

```text
rl_training/scripted_demo_eval_report.md
rl_training/scripted_demo_eval_report.json
```

The `pinch` check validates close-only behavior using end-effector distance, gripper closure, and success signals. The `lift_hold` check validates the current assisted visualization path by checking success, gripper closure, assisted attach acquisition, max lift height, and final lift height.

This is a regression report for engineering progress. It is not a trained-policy score and does not prove contact-physical grasping.

## PPO Smoke Test

Files:

```text
rl_training/train_ppo.py
rl_training/evaluate_policy.py
```

Current dependency versions:

```text
gymnasium 1.3.0
stable-baselines3 2.9.0
torch 2.13.0+cpu
```

Current validated run:

```text
total_timesteps = 32
device = cpu
```

Saved artifacts:

```text
rl_training/models/ppo_arm_task_smoke.zip
rl_training/ppo_smoke_train_output.txt
rl_training/ppo_smoke_eval_output.txt
```

## What This Proves

- ROS 2 C++ nodes can expose an RL-style task interface.
- The observation now includes a task-space signal, not only joint states.
- Reward now exposes separate distance, gripper, lift, and velocity terms.
- The target cube position is parsed from Gazebo's live world pose topic by entity name.
- The target cube can be reset to a deterministic Gazebo pose at the start of an episode.
- Python can call ROS services/topics and provide Gymnasium-style `reset()` / `step(action)`.
- A deterministic scripted demo can reuse the same environment interface to show pre-grasp alignment, gripper-close behavior, and assisted lift-and-hold visualization.
- Scripted demos can now be evaluated into committed Markdown/JSON reports instead of relying only on screen recordings.
- The project now has a first-pass perception-task-control framework for color sorting with RGB camera detection and active target publication.
- Stable-Baselines3 PPO can run against the environment.
- A model can be saved and loaded for evaluation.

## What It Does Not Prove Yet

- It does not yet use true contact sensors, so grasp success is still an engineered proximity-plus-closure signal.
- The lift-and-hold demo uses assisted Gazebo pose updates rather than contact physics.
- The color sorting grasp constraint is also an engineering pose constraint, not a physical fixed joint or contact-sensor grasp.
- The lift-and-hold demo pauses Gazebo at the final frame; the next run unpauses it automatically.
- The current named-pose bridge uses a Python text parser around `gz topic -e` because Gazebo Transport C++ development headers are not installed in the VM.
- The end-effector position is approximate forward kinematics, not a full TF-based or Gazebo-derived pose.
- It does not solve full embodied manipulation.
- It is not sim-to-real ready.

## Next Technical Improvements

- Replace the Python named-pose parser with a native Gazebo Transport subscriber.
- Replace simplified end-effector estimation with TF or a more complete forward-kinematics model.
- Add gripper contact sensing and stronger grasp/lift success conditions.
- Replace assisted cube pose updates with a real grasp constraint or contact-driven lifting.
- Replace smoke-test joint limits with a more complete planning/control layer.
- Add video demonstration after the visual task behavior looks more natural.
