"""Scripted approach-and-close demo for the Gazebo arm task.

This is not a learned policy. It is a deterministic engineering demo that
exercises the same Gymnasium-style environment used by RL training:

1. reset the cube / arm / evaluator
2. move the arm slightly toward the cube
3. close the gripper while holding the arm near the cube

The goal is to provide a repeatable visual sanity check before recording a
better project demo video.
"""

from __future__ import annotations

import argparse
from typing import Iterable, List, Tuple

import numpy as np
import rclpy

try:
    from rl_training.arm_gazebo_env import ArmGazeboEnv
except ModuleNotFoundError:
    from arm_gazebo_env import ArmGazeboEnv


ActionStep = Tuple[str, List[float]]


def build_scripted_actions() -> List[ActionStep]:
    """Return a conservative approach + gripper-close sequence."""

    return [
        ("approach_1", [0.0, 1.0, 0.0, 0.0]),
        ("approach_2", [0.0, 1.0, 0.0, 0.0]),
        ("approach_3", [0.0, 1.0, 0.0, 0.0]),
        ("close_1", [0.0, 0.0, 0.0, -1.0]),
        ("close_2", [0.0, 0.0, 0.0, -1.0]),
        ("close_3", [0.0, 0.0, 0.0, -1.0]),
        ("close_4", [0.0, 0.0, 0.0, -1.0]),
        ("close_5", [0.0, 0.0, 0.0, -1.0]),
        ("hold", [0.0, 0.0, 0.0, 0.0]),
    ]


def format_metric(value: object) -> str:
    if isinstance(value, float):
        return f"{value:.4f}"
    return str(value)


def print_step(
    label: str,
    action: Iterable[float],
    reward: float,
    terminated: bool,
    truncated: bool,
    info: dict,
) -> None:
    evaluation = info.get("evaluation", {})
    fields = {
        "label": label,
        "action": np.round(np.asarray(list(action), dtype=np.float32), 3).tolist(),
        "reward": reward,
        "distance": evaluation.get("task_distance"),
        "gripper_closed": evaluation.get("gripper_closed"),
        "gripper_opening": evaluation.get("gripper_opening"),
        "success": evaluation.get("success"),
        "done": evaluation.get("done"),
        "terminated": terminated,
        "truncated": truncated,
    }
    print(" ".join(f"{key}={format_metric(value)}" for key, value in fields.items()))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--seed", type=int, default=101)
    parser.add_argument(
        "--stop-on-done",
        action="store_true",
        help="Stop the scripted sequence if the evaluator reports done.",
    )
    args = parser.parse_args()

    env = ArmGazeboEnv(require_cube_reset=True)
    try:
        observation, info = env.reset(seed=args.seed)
        print(f"reset observation={np.round(observation, 4).tolist()} info={info}")

        for label, action_values in build_scripted_actions():
            action = np.asarray(action_values, dtype=np.float32)
            observation, reward, terminated, truncated, info = env.step(action)
            print_step(label, action, reward, terminated, truncated, info)
            if args.stop_on_done and (terminated or truncated):
                break
    finally:
        env.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
