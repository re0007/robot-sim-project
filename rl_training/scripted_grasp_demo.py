"""Scripted approach-and-close demo for the Gazebo arm task.

This is not a learned policy. It is a deterministic engineering demo that
exercises the same Gymnasium-style environment used by RL training:

1. reset the cube / arm / evaluator
2. open the gripper in the reset pre-grasp pose
3. close the gripper while holding the arm near the cube
4. optionally use legacy approach profiles for comparison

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


def build_compact_actions() -> List[ActionStep]:
    """Return a short grasp-first sequence from the reset pre-grasp pose."""

    return [
        ("pre_grasp_hold", [0.0, 0.0, 0.0, 0.0]),
        ("close_1", [0.0, 0.0, 0.0, -1.0]),
        ("close_2", [0.0, 0.0, 0.0, -1.0]),
        ("close_3", [0.0, 0.0, 0.0, -1.0]),
        ("close_4", [0.0, 0.0, 0.0, -1.0]),
        ("close_5", [0.0, 0.0, 0.0, -1.0]),
        ("hold", [0.0, 0.0, 0.0, 0.0]),
    ]


def build_wide_actions() -> List[ActionStep]:
    """Return the older wider approach sequence for comparison."""

    return [
        ("retreat_1", [0.0, -1.0, 0.0, 0.0]),
        ("retreat_2", [0.0, -1.0, 0.0, 0.0]),
        ("retreat_3", [0.0, -1.0, 0.0, 0.0]),
        ("retreat_4", [0.0, -1.0, 0.0, 0.0]),
        ("hold_far", [0.0, 0.0, 0.0, 0.0]),
        ("approach_1", [0.0, 1.0, 0.0, 0.0]),
        ("approach_2", [0.0, 1.0, 0.0, 0.0]),
        ("approach_3", [0.0, 1.0, 0.0, 0.0]),
        ("approach_4", [0.0, 1.0, 0.0, 0.0]),
        ("approach_5", [0.0, 1.0, 0.0, 0.0]),
        ("approach_6", [0.0, 1.0, 0.0, 0.0]),
        ("approach_7", [0.0, 1.0, 0.0, 0.0]),
        ("pre_grasp_hold", [0.0, 0.0, 0.0, 0.0]),
        ("close_1", [0.0, 0.0, 0.0, -1.0]),
        ("close_2", [0.0, 0.0, 0.0, -1.0]),
        ("close_3", [0.0, 0.0, 0.0, -1.0]),
        ("close_4", [0.0, 0.0, 0.0, -1.0]),
        ("close_5", [0.0, 0.0, 0.0, -1.0]),
        ("hold", [0.0, 0.0, 0.0, 0.0]),
    ]


def build_pinch_actions() -> List[ActionStep]:
    """Return the default grasp demo: hold alignment, close, then hold."""

    return build_compact_actions()


def build_scripted_actions(profile: str) -> List[ActionStep]:
    """Return the requested scripted sequence."""

    if profile == "pinch":
        return build_pinch_actions()
    if profile == "compact":
        return build_compact_actions()
    if profile == "wide":
        return build_wide_actions()
    raise ValueError(f"Unknown scripted demo profile: {profile}")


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
        "--profile",
        choices=["pinch", "compact", "wide"],
        default="pinch",
        help="Use 'pinch' for the grasp-first demo or 'wide' for the older approach arc.",
    )
    parser.add_argument(
        "--settle-time",
        type=float,
        default=0.5,
        help="Seconds to wait after each action. Larger values make the visual demo clearer.",
    )
    parser.add_argument(
        "--stop-on-done",
        action="store_true",
        help="Stop the scripted sequence if the evaluator reports done.",
    )
    args = parser.parse_args()

    env = ArmGazeboEnv(require_cube_reset=True, settle_time=args.settle_time)
    try:
        observation, info = env.reset(seed=args.seed)
        print(f"reset observation={np.round(observation, 4).tolist()} info={info}")

        print(f"profile={args.profile} settle_time={args.settle_time}")
        for label, action_values in build_scripted_actions(args.profile):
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
