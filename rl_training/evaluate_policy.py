"""Evaluate a saved PPO smoke-test policy against the ROS 2 arm environment."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import rclpy
from stable_baselines3 import PPO

from arm_gazebo_env import ArmGazeboEnv


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model-path", type=Path, default=Path("rl_training/models/ppo_arm_task_smoke.zip"))
    parser.add_argument("--steps", type=int, default=10)
    args = parser.parse_args()

    env = ArmGazeboEnv()
    try:
        model = PPO.load(str(args.model_path), device="cpu")
        observation, info = env.reset()
        print(f"reset observation={np.round(observation, 4).tolist()} info={info}")

        for step in range(args.steps):
            action, _ = model.predict(observation, deterministic=True)
            observation, reward, terminated, truncated, info = env.step(action)
            print(
                "step={step} action={action} reward={reward:.4f} "
                "terminated={terminated} truncated={truncated} info={info}".format(
                    step=step,
                    action=np.round(action, 3).tolist(),
                    reward=reward,
                    terminated=terminated,
                    truncated=truncated,
                    info=info,
                )
            )
            if terminated or truncated:
                break
    finally:
        env.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
