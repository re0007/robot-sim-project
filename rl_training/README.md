# RL Training

This folder contains the Python-side reinforcement learning wrapper for the ROS 2 / Gazebo robot arm task.

## Current Scope

The current stage includes:

- a Gymnasium-compatible environment wrapper
- a color-sorting Gymnasium-compatible environment wrapper
- a random-policy smoke test
- a deterministic scripted grasp demo
- a deterministic scripted-demo evaluation report
- a short PPO smoke-test trainer
- a saved smoke-test PPO model

It connects to the ROS 2 task interfaces:

- `/arm_task/action`
- `/arm_task/reset`
- `/arm_task/reset_cube`
- `/arm_task/evaluator_reset`
- `/arm_task/observation`
- `/arm_task/reward`
- `/arm_task/done`
- `/arm_task/evaluation`

## Prerequisites

Start Gazebo first:

```bash
cd ~/robot_ws
source install/setup.bash
ros2 launch robot_sim_project gazebo.launch.py
```

`gazebo.launch.py` starts the task world, controller stack, cube reset service, observation publisher, and evaluator automatically. After the launch finishes loading controllers, the Python environment can call `reset()` and `step()` directly.

## Random Policy Smoke Test

```bash
cd ~/robot_ws/src/robot-sim-project
source /opt/ros/lyrical/setup.bash
source ~/robot_ws/install/setup.bash
python3 rl_training/random_policy_test.py --steps 10
```

Expected result:

- `reset()` returns a 20-dimensional observation with joint state, approximate end-effector position, target cube position, end-effector-to-cube vector, and distance.
- `reset()` calls `/arm_task/reset_cube` when available, then resets the arm command and evaluator state.
- The reset arm pose is task-oriented, so the approximate end-effector-to-cube distance should be much smaller than the old upright demo pose.
- Each `step(action)` publishes a 4-dimensional action.
- Each step returns observation, reward, terminated, truncated, and info.
- `info["evaluation"]` includes distance, gripper, lift, velocity, success, done, and step-count metrics.

## Scripted Grasp Demo

```bash
cd ~/robot_ws/src/robot-sim-project
source /opt/ros/lyrical/setup.bash
source ~/robot_ws/install/setup.bash
python3 rl_training/scripted_grasp_demo.py
```

Expected result:

- The script resets the episode through the same environment wrapper.
- The default `lift_hold` profile holds the reset pre-grasp alignment, closes the gripper, then uses assisted Gazebo pose updates to lift and hold the cube for visual recording.
- The demo keeps the cube attached for a final hold segment and pauses Gazebo at the end so the video does not show the cube dropping after the script exits.
- The reset pose opens the gripper to the full `0.04` command, so the close phase is visually distinct from the approach phase.
- The default per-action wait is `0.5` seconds so the motion is easier to see in a screen recording.
- Each printed step includes action, reward, end-effector height, cube height, task distance, gripper opening / closed ratio, success, and done.

Use the close-only grasp demo with:

```bash
python3 rl_training/scripted_grasp_demo.py --profile pinch
```

Use the older retreat-and-approach arc with:

```bash
python3 rl_training/scripted_grasp_demo.py --profile wide
```

Generated artifact:

```text
rl_training/scripted_grasp_demo_output.txt
```

## Scripted Demo Evaluation

Run the repeatable scripted-demo regression check with Gazebo already open:

```bash
cd ~/robot_ws/src/robot-sim-project
source /opt/ros/lyrical/setup.bash
source ~/robot_ws/install/setup.bash
python3 rl_training/evaluate_scripted_demo.py --profiles pinch lift_hold
```

Expected result:

- `pinch` passes when the gripper closes around the cube area and the end effector reaches within the configured distance threshold.
- `lift_hold` passes when a grasp-like success signal appears, the assisted attach offset is acquired, and the cube is lifted and still above the table at the final frame.
- The script writes a Markdown report for humans and a JSON report for future automated checks.

Generated artifacts:

```text
rl_training/scripted_demo_eval_report.md
rl_training/scripted_demo_eval_report.json
```

The `lift_hold` profile still uses assisted Gazebo pose updates for visualization. Treat this as an engineering validation layer before replacing it with contact-aware grasp constraints or sensors.

## Dependency Notes

The VM uses an isolated virtual environment:

```bash
python3 -m venv --system-site-packages ~/robot_ws/rl_venv
source ~/robot_ws/rl_venv/bin/activate
pip install gymnasium
pip install torch --index-url https://download.pytorch.org/whl/cpu
pip install stable-baselines3
```

Current VM check:

- `rclpy`: available
- `numpy`: available
- `gymnasium`: 1.3.0
- `stable-baselines3`: 2.9.0
- `torch`: 2.13.0+cpu

CPU-only PyTorch is used to avoid downloading large CUDA packages inside VMware.

## PPO Smoke Test

Train a tiny PPO model:

```bash
cd ~/robot_ws/src/robot-sim-project
source /opt/ros/lyrical/setup.bash
source ~/robot_ws/install/setup.bash
source ~/robot_ws/rl_venv/bin/activate
python rl_training/train_ppo.py --total-timesteps 32
```

Evaluate the saved model:

```bash
python rl_training/evaluate_policy.py --model-path rl_training/models/ppo_arm_task_smoke.zip --steps 5
```

Generated artifacts:

```text
rl_training/models/ppo_arm_task_smoke.zip
rl_training/ppo_smoke_train_output.txt
rl_training/ppo_smoke_eval_output.txt
```

This is a pipeline validation run, not a converged policy.

## Color Sorting Framework Smoke Demo

Run after Gazebo is open:

```bash
cd ~/robot_ws/src/robot-sim-project
source /opt/ros/lyrical/setup.bash
source ~/robot_ws/install/setup.bash
python3 rl_training/scripted_color_sort_demo.py
```

`ColorSortingGazeboEnv` keeps the same 4D action as `ArmGazeboEnv`, then extends observation with the active color target, target basket, color one-hot, task-stage one-hot, task vectors, and completion flags. This is the first framework pass for red / blue / green cube sorting; it is not yet a trained high-speed policy.
