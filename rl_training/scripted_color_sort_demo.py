"""Scripted contact-physics smoke demo for the color sorting task framework."""

from __future__ import annotations

import argparse
import functools
import json
import math
from typing import Iterable, Tuple

import numpy as np
import rclpy

try:
    from rl_training.color_sorting_gazebo_env import ColorSortingGazeboEnv
except ModuleNotFoundError:
    from color_sorting_gazebo_env import ColorSortingGazeboEnv


ARM_ACTION_SCALE = 0.035
GRIPPER_ACTION_SCALE = 0.008
HOME_JOINTS = np.asarray([0.0, 0.0, 0.0, 0.0], dtype=np.float64)
LINK1 = 0.8
LINK2 = 0.7
LINK3_WITH_TIP = 0.79
SHOULDER_HEIGHT = 0.14
ARM_LOWER = np.asarray([-1.57, -1.00, -1.30, -1.30], dtype=np.float64)
ARM_UPPER = np.asarray([1.57, 1.20, 1.40, 1.40], dtype=np.float64)


def _wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _planar_fk(joints: Iterable[float]) -> Tuple[float, float, float]:
    shoulder, elbow, wrist = joints
    theta1 = shoulder
    theta2 = shoulder + elbow
    theta3 = shoulder + elbow + wrist
    reach = (
        LINK1 * math.sin(theta1)
        + LINK2 * math.sin(theta2)
        + LINK3_WITH_TIP * math.sin(theta3)
    )
    z = (
        SHOULDER_HEIGHT
        + LINK1 * math.cos(theta1)
        + LINK2 * math.cos(theta2)
        + LINK3_WITH_TIP * math.cos(theta3)
    )
    return reach, z, theta3


@functools.lru_cache(maxsize=128)
def _solve_planar_ik(reach: float, z: float, wrist_angle: float = 2.0) -> Tuple[float, float, float]:
    """Small local-search IK for the 3 pitch joints in the arm plane."""

    target = np.asarray([reach, z, wrist_angle], dtype=np.float64)

    def score(candidate: np.ndarray) -> float:
        r, zz, theta = _planar_fk(candidate)
        return (
            10.0 * (r - target[0]) ** 2
            + 10.0 * (zz - target[1]) ** 2
            + 0.08 * _wrap_angle(theta - target[2]) ** 2
        )

    seeds = [
        HOME_JOINTS[1:].copy(),
        np.asarray([-0.64, 1.34, 1.16], dtype=np.float64),
        np.asarray([-0.67, 1.40, 1.10], dtype=np.float64),
        np.asarray([-0.52, 1.13, 1.37], dtype=np.float64),
        np.asarray([-0.80, 1.40, 1.20], dtype=np.float64),
    ]
    best = min((score(seed), seed.copy()) for seed in seeds)
    for seed in seeds:
        current = seed.copy()
        best_score = score(current)
        for step in (0.36, 0.18, 0.09, 0.045, 0.022, 0.011):
            improved = True
            while improved:
                improved = False
                for joint_index in range(3):
                    for sign in (-1.0, 1.0):
                        candidate = current.copy()
                        candidate[joint_index] += sign * step
                        candidate = np.clip(candidate, ARM_LOWER[1:], ARM_UPPER[1:])
                        candidate_score = score(candidate)
                        if candidate_score + 1e-8 < best_score:
                            current = candidate
                            best_score = candidate_score
                            improved = True
        if best_score < best[0]:
            best = (best_score, current.copy())
    return tuple(float(v) for v in best[1])


def _target_joints_for_point(x: float, y: float, z: float) -> np.ndarray:
    yaw = math.atan2(y, x)
    reach = max(0.20, math.hypot(x, y))
    shoulder, elbow, wrist = _solve_planar_ik(round(reach, 3), round(z, 3))
    return np.asarray([yaw, shoulder, elbow, wrist], dtype=np.float64)


def _radial_offset_point(point: np.ndarray, radial_offset: float, z_offset: float) -> tuple[float, float, float]:
    xy_norm = max(1e-6, math.hypot(float(point[0]), float(point[1])))
    return (
        float(point[0]) + radial_offset * float(point[0]) / xy_norm,
        float(point[1]) + radial_offset * float(point[1]) / xy_norm,
        float(point[2]) + z_offset,
    )


def _action_to_targets(
    observation: np.ndarray,
    joint_target: np.ndarray,
    gripper_target: float,
) -> np.ndarray:
    current_joints = observation[:4].astype(np.float64)
    current_gripper = 0.5 * (float(observation[4]) + float(observation[5]))
    joint_error = joint_target - current_joints
    joint_error[0] = _wrap_angle(joint_error[0])
    arm_action = np.clip(joint_error / ARM_ACTION_SCALE, -1.0, 1.0)
    gripper_action = np.clip((gripper_target - current_gripper) / GRIPPER_ACTION_SCALE, -1.0, 1.0)
    return np.asarray([*arm_action, gripper_action], dtype=np.float32)


def action_for_stage(observation: np.ndarray, info: dict, stage_step: int) -> np.ndarray:
    sorting = info.get("color_sorting", {})
    target = sorting.get("active_target")
    if not target or target[0] < 0:
        return _action_to_targets(observation, HOME_JOINTS, 0.04)

    block = np.asarray(target[1:4], dtype=np.float64)
    basket = np.asarray(target[4:7], dtype=np.float64)
    stage_id = int(sorting.get("stage_id") or 0)

    if stage_id in (0, 1, 2):
        point = _radial_offset_point(block, radial_offset=0.09, z_offset=0.25)
        return _action_to_targets(observation, _target_joints_for_point(*point), 0.04)

    if stage_id == 3:
        z_offset = 0.12 if stage_step < 5 else 0.04
        point = _radial_offset_point(block, radial_offset=0.09, z_offset=z_offset)
        gripper = 0.04 if stage_step < 8 else 0.0
        return _action_to_targets(observation, _target_joints_for_point(*point), gripper)

    if stage_id == 4:
        point = (block[0], block[1], block[2] + 0.30)
        return _action_to_targets(observation, _target_joints_for_point(*point), 0.0)

    if stage_id == 5:
        point = (basket[0], basket[1], basket[2] + 0.18)
        return _action_to_targets(observation, _target_joints_for_point(*point), 0.0)

    if stage_id == 6:
        point = (basket[0], basket[1], basket[2] + 0.08)
        gripper = 0.0 if stage_step < 4 else 0.04
        return _action_to_targets(observation, _target_joints_for_point(*point), gripper)

    if stage_id == 7:
        point = (basket[0], basket[1], basket[2] + 0.18)
        return _action_to_targets(observation, _target_joints_for_point(*point), 0.04)

    return _action_to_targets(observation, HOME_JOINTS, 0.04)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--settle-time", type=float, default=0.35)
    parser.add_argument("--max-steps", type=int, default=180)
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
            action = action_for_stage(observation, info, stage_step)
            observation, reward, terminated, truncated, info = env.step(action)
            stage_step += 1
            sorting = info.get("color_sorting", {})
            completed = float(sorting.get("completed_count") or 0.0)
            print(
                "step={step} stage_step={stage_step} reward={reward:.4f} terminated={terminated} "
                "completed={completed} stage={stage} active={active} action={action}".format(
                    step=step,
                    stage_step=stage_step,
                    reward=reward,
                    terminated=terminated,
                    completed=completed,
                    stage=sorting.get("stage_id"),
                    active=sorting.get("state", {}).get("active_color"),
                    action=np.round(action, 3).tolist(),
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
