"""Train a tiny PPO policy against the ROS 2 / Gazebo arm task environment.

This is a smoke-test trainer. It proves that Stable-Baselines3 can call the
ROS-backed environment through reset() and step(action). It is intentionally
small and should not be read as a converged manipulation policy.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import rclpy
from stable_baselines3 import PPO
from stable_baselines3.common.monitor import Monitor

from arm_gazebo_env import ArmGazeboEnv


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--total-timesteps", type=int, default=32)
    parser.add_argument("--model-path", type=Path, default=Path("rl_training/models/ppo_arm_task_smoke"))
    parser.add_argument("--seed", type=int, default=7)
    args = parser.parse_args()

    args.model_path.parent.mkdir(parents=True, exist_ok=True)

    env = Monitor(ArmGazeboEnv())
    try:
        model = PPO(
            "MlpPolicy",
            env,
            n_steps=8,
            batch_size=4,
            n_epochs=1,
            gamma=0.95,
            learning_rate=3e-4,
            seed=args.seed,
            verbose=1,
            device="cpu",
        )
        model.learn(total_timesteps=args.total_timesteps)
        model.save(str(args.model_path))
        print(f"saved_model={args.model_path}.zip")
    finally:
        env.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
