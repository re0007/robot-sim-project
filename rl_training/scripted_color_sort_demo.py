"""Scripted smoke demo for the color sorting task framework."""

from __future__ import annotations

import argparse
import json

import numpy as np
import rclpy

try:
    from rl_training.color_sorting_gazebo_env import ColorSortingGazeboEnv
except ModuleNotFoundError:
    from color_sorting_gazebo_env import ColorSortingGazeboEnv


def action_for_stage(stage_id: int, stage_step: int) -> np.ndarray:
    """Small deterministic baseline that lets the ROS task state machine drive timing."""

    if stage_id == 3:  # grasp
        if stage_step < 2:
            return np.asarray([0.0, 0.0, 0.0, 0.0], dtype=np.float32)
        return np.asarray([0.0, 0.0, 0.0, -1.0], dtype=np.float32)
    if stage_id in (4, 5):  # lift / move_to_basket
        if stage_id == 4 and stage_step < 3:
            return np.asarray([0.0, 0.0, 0.0, -1.0], dtype=np.float32)
        if stage_id == 4:
            return np.asarray([0.0, -0.45, 0.15, -1.0], dtype=np.float32)
        return np.asarray([0.35, -0.25, 0.05, -1.0], dtype=np.float32)
    if stage_id in (6, 7):  # release / verify
        return np.asarray([0.0, 0.0, 0.0, 1.0], dtype=np.float32)
    return np.asarray([0.0, 0.0, 0.0, 0.0], dtype=np.float32)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--settle-time", type=float, default=0.35)
    parser.add_argument("--max-steps", type=int, default=120)
    args = parser.parse_args()

    env = ColorSortingGazeboEnv(settle_time=args.settle_time)
    try:
        observation, info = env.reset(seed=202)
        print(f"reset observation_size={len(observation)} info={json.dumps(info, sort_keys=True)}")
        previous_completed = 0.0
        previous_stage = None
        stage_step = 0
        for step in range(args.max_steps):
            sorting_before = info.get("color_sorting", {})
            stage_before = int(sorting_before.get("stage_id") or 0)
            if stage_before != previous_stage:
                previous_stage = stage_before
                stage_step = 0
            action = action_for_stage(stage_before, stage_step)
            observation, reward, terminated, truncated, info = env.step(action)
            stage_step += 1
            sorting = info.get("color_sorting", {})
            completed = float(sorting.get("completed_count") or 0.0)
            print(
                "step={step} stage_step={stage_step} reward={reward:.4f} terminated={terminated} "
                "completed={completed} stage={stage} active={active}".format(
                    step=step,
                    stage_step=stage_step,
                    reward=reward,
                    terminated=terminated,
                    completed=completed,
                    stage=sorting.get("stage_id"),
                    active=sorting.get("state", {}).get("active_color"),
                )
            )
            if terminated or truncated:
                if completed >= 3.0:
                    env.reset_arm_pose()
                    print("final_arm_pose_reset=True")
                break
            if completed > previous_completed:
                previous_completed = completed
                if completed < 3.0:
                    env.reset_arm_pose()
                    print(f"arm_pose_reset_after_completed={completed}")
    finally:
        env.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
