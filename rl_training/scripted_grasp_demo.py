"""Scripted grasp and lift demo for the Gazebo arm task.

This is not a learned policy. It is a deterministic engineering demo that
exercises the same Gymnasium-style environment used by RL training:

1. reset the cube / arm / evaluator
2. open the gripper in the reset pre-grasp pose
3. close the gripper while holding the arm near the cube
4. optionally use assisted Gazebo pose updates to show lift-and-hold behavior
5. optionally use legacy approach profiles for comparison

The goal is to provide a repeatable visual sanity check before recording a
better project demo video.
"""

from __future__ import annotations

import argparse
import subprocess
import time
from typing import Iterable, List, Tuple

import numpy as np
import rclpy
from std_msgs.msg import Float64MultiArray

try:
    from rl_training.arm_gazebo_env import ArmGazeboEnv
except ModuleNotFoundError:
    from arm_gazebo_env import ArmGazeboEnv


ActionStep = Tuple[str, List[float]]


def build_lift_hold_actions() -> List[ActionStep]:
    """Return the default demo: close, lift the arm, then hold the cube."""

    return [
        ("pre_grasp_hold", [0.0, 0.0, 0.0, 0.0]),
        ("close_1", [0.0, 0.0, 0.0, -1.0]),
        ("close_2", [0.0, 0.0, 0.0, -1.0]),
        ("close_3", [0.0, 0.0, 0.0, -1.0]),
        ("close_4", [0.0, 0.0, 0.0, -1.0]),
        ("close_5", [0.0, 0.0, 0.0, -1.0]),
        ("lift_1", [0.0, -1.0, 0.0, 0.0]),
        ("lift_2", [0.0, -1.0, 0.0, 0.0]),
        ("lift_3", [0.0, -1.0, 0.0, 0.0]),
        ("lift_4", [0.0, -1.0, 0.0, 0.0]),
        ("hold_lift_1", [0.0, 0.0, 0.0, 0.0]),
        ("hold_lift_2", [0.0, 0.0, 0.0, 0.0]),
        ("hold_lift_3", [0.0, 0.0, 0.0, 0.0]),
    ]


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

    if profile == "lift_hold":
        return build_lift_hold_actions()
    if profile == "pinch":
        return build_pinch_actions()
    if profile == "compact":
        return build_compact_actions()
    if profile == "wide":
        return build_wide_actions()
    raise ValueError(f"Unknown scripted demo profile: {profile}")


def set_cube_pose(
    world_name: str,
    cube_name: str,
    position: np.ndarray,
    timeout_ms: int,
) -> bool:
    """Set the Gazebo cube pose through `gz service`."""

    request = (
        f'name: "{cube_name}" '
        f"position {{ x: {position[0]} y: {position[1]} z: {position[2]} }} "
        "orientation { w: 1 }"
    )
    result = subprocess.run(
        [
            "gz",
            "service",
            "-s",
            f"/world/{world_name}/set_pose",
            "--reqtype",
            "gz.msgs.Pose",
            "--reptype",
            "gz.msgs.Boolean",
            "--timeout",
            str(timeout_ms),
            "--req",
            request,
        ],
        check=False,
        capture_output=True,
        text=True,
        timeout=max(1.0, timeout_ms / 1000.0 + 1.0),
    )
    output = (result.stdout or "") + (result.stderr or "")
    return result.returncode == 0 and "data: true" in output


def set_world_paused(world_name: str, paused: bool, timeout_ms: int) -> bool:
    """Pause or unpause the Gazebo world through `gz service`."""

    result = subprocess.run(
        [
            "gz",
            "service",
            "-s",
            f"/world/{world_name}/control",
            "--reqtype",
            "gz.msgs.WorldControl",
            "--reptype",
            "gz.msgs.Boolean",
            "--timeout",
            str(timeout_ms),
            "--req",
            f"pause: {'true' if paused else 'false'}",
        ],
        check=False,
        capture_output=True,
        text=True,
        timeout=max(1.0, timeout_ms / 1000.0 + 1.0),
    )
    output = (result.stdout or "") + (result.stderr or "")
    return result.returncode == 0 and "data: true" in output


def update_assisted_cube_pose(
    env: ArmGazeboEnv,
    observation: np.ndarray,
    attach_offset: np.ndarray,
    world_name: str,
    cube_name: str,
    timeout_ms: int,
    pulses: int,
    pulse_dt: float,
    z_bias: float,
) -> Tuple[np.ndarray, float, bool, dict]:
    """Keep the cube visually attached near the gripper for lift-and-hold demo."""

    ee_position = observation[10:13].astype(np.float64)
    target_position = ee_position + attach_offset
    target_position[2] += z_bias
    env._data.reward = None
    env._data.done = None
    env._data.evaluation = None
    for _ in range(max(1, pulses)):
        set_cube_pose(world_name, cube_name, target_position, timeout_ms)
        time.sleep(max(0.0, pulse_dt))
    env._spin_for(0.2)
    refreshed_observation = env._wait_for_observation()
    refreshed_reward = env._wait_for_reward()
    refreshed_done = env._wait_for_done()
    return refreshed_observation, refreshed_reward, refreshed_done, env._make_info()


def assisted_step(
    env: ArmGazeboEnv,
    action: np.ndarray,
    attach_offset: np.ndarray,
    world_name: str,
    cube_name: str,
    timeout_ms: int,
    settle_time: float,
    pulse_dt: float,
    z_bias: float,
) -> Tuple[np.ndarray, float, bool, bool, dict]:
    """Publish an action while repeatedly moving the cube with the gripper."""

    env._data.reward = None
    env._data.done = None
    env._data.evaluation = None

    msg = Float64MultiArray()
    msg.data = np.clip(action, -1.0, 1.0).astype(float).tolist()
    env.action_pub.publish(msg)

    deadline = time.monotonic() + settle_time
    while time.monotonic() < deadline:
        rclpy.spin_once(env.node, timeout_sec=0.03)
        if env._data.observation is not None:
            observation = env._data.observation.copy()
            target_position = observation[10:13].astype(np.float64) + attach_offset
            target_position[2] += z_bias
            set_cube_pose(world_name, cube_name, target_position, timeout_ms)
        time.sleep(max(0.0, pulse_dt))

    observation = env._wait_for_observation()
    reward = env._wait_for_reward()
    done = env._wait_for_done()
    return observation, reward, bool(done), False, env._make_info()


def assisted_final_hold(
    env: ArmGazeboEnv,
    attach_offset: np.ndarray,
    world_name: str,
    cube_name: str,
    timeout_ms: int,
    hold_time: float,
    pulse_dt: float,
    z_bias: float,
) -> Tuple[np.ndarray, float, bool, dict]:
    """Keep the cube attached for a final recording hold segment."""

    env._data.reward = None
    env._data.done = None
    env._data.evaluation = None
    deadline = time.monotonic() + max(0.0, hold_time)
    last_observation = env._wait_for_observation()
    while time.monotonic() < deadline:
        rclpy.spin_once(env.node, timeout_sec=0.03)
        if env._data.observation is not None:
            last_observation = env._data.observation.copy()
        target_position = last_observation[10:13].astype(np.float64) + attach_offset
        target_position[2] += z_bias
        set_cube_pose(world_name, cube_name, target_position, timeout_ms)
        time.sleep(max(0.0, pulse_dt))

    env._spin_for(0.2)
    observation = env._wait_for_observation()
    reward = env._wait_for_reward()
    done = env._wait_for_done()
    return observation, reward, bool(done), env._make_info()


def format_metric(value: object) -> str:
    if isinstance(value, float):
        return f"{value:.4f}"
    return str(value)


def print_step(
    label: str,
    action: Iterable[float],
    observation: np.ndarray,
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
        "ee_z": float(observation[12]),
        "cube_z": float(observation[15]),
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
        choices=["lift_hold", "pinch", "compact", "wide"],
        default="lift_hold",
        help="Use 'lift_hold' for the grasp-and-lift demo or 'pinch' for close-only.",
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
    parser.add_argument("--world-name", default="pick_place_world")
    parser.add_argument("--cube-name", default="target_cube")
    parser.add_argument("--gz-timeout-ms", type=int, default=2000)
    parser.add_argument(
        "--disable-assisted-lift",
        action="store_true",
        help="Disable Gazebo set_pose updates used by the lift_hold visual demo.",
    )
    parser.add_argument(
        "--assist-pulses",
        type=int,
        default=3,
        help="Number of set_pose pulses after each lift/hold action.",
    )
    parser.add_argument(
        "--assist-pulse-dt",
        type=float,
        default=0.04,
        help="Seconds between assisted set_pose pulses.",
    )
    parser.add_argument(
        "--assist-z-bias",
        type=float,
        default=0.06,
        help="Vertical offset added during assisted lift to keep the cube inside the gripper.",
    )
    parser.add_argument(
        "--final-hold-time",
        type=float,
        default=4.0,
        help="Seconds to keep the lifted cube attached at the end of lift_hold.",
    )
    parser.add_argument(
        "--pause-at-end",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Pause Gazebo at the end of lift_hold so the recording freezes on the held cube.",
    )
    args = parser.parse_args()

    set_world_paused(args.world_name, False, args.gz_timeout_ms)

    env = ArmGazeboEnv(require_cube_reset=True, settle_time=args.settle_time)
    try:
        observation, info = env.reset(seed=args.seed)
        print(f"reset observation={np.round(observation, 4).tolist()} info={info}")

        print(f"profile={args.profile} settle_time={args.settle_time}")
        attach_offset = None
        assisted_lift = args.profile == "lift_hold" and not args.disable_assisted_lift
        for label, action_values in build_scripted_actions(args.profile):
            action = np.asarray(action_values, dtype=np.float32)
            if assisted_lift and attach_offset is not None and (
                label.startswith("lift") or label.startswith("hold_lift")
            ):
                observation, reward, terminated, truncated, info = assisted_step(
                    env,
                    action,
                    attach_offset,
                    args.world_name,
                    args.cube_name,
                    args.gz_timeout_ms,
                    args.settle_time,
                    args.assist_pulse_dt,
                    args.assist_z_bias,
                )
            else:
                observation, reward, terminated, truncated, info = env.step(action)

            evaluation = info.get("evaluation", {})
            if (
                assisted_lift
                and attach_offset is None
                and float(evaluation.get("success", 0.0)) >= 1.0
                and float(evaluation.get("gripper_closed", 0.0)) >= 0.75
            ):
                attach_offset = observation[13:16].astype(np.float64) - observation[10:13].astype(np.float64)
                print(f"assist_attach offset={np.round(attach_offset, 4).tolist()}")

            if assisted_lift and attach_offset is not None and (
                label.startswith("lift") or label.startswith("hold_lift")
            ):
                observation, reward, done, info = update_assisted_cube_pose(
                    env,
                    observation,
                    attach_offset,
                    args.world_name,
                    args.cube_name,
                    args.gz_timeout_ms,
                    args.assist_pulses,
                    args.assist_pulse_dt,
                    args.assist_z_bias,
                )
                terminated = bool(done)

            print_step(label, action, observation, reward, terminated, truncated, info)
            if args.stop_on_done and (terminated or truncated):
                break

        if assisted_lift and attach_offset is not None and args.final_hold_time > 0.0:
            observation, reward, done, info = assisted_final_hold(
                env,
                attach_offset,
                args.world_name,
                args.cube_name,
                args.gz_timeout_ms,
                args.final_hold_time,
                args.assist_pulse_dt,
                args.assist_z_bias,
            )
            print_step(
                "final_hold",
                [0.0, 0.0, 0.0, 0.0],
                observation,
                reward,
                bool(done),
                False,
                info,
            )
            if args.pause_at_end:
                paused = set_world_paused(args.world_name, True, args.gz_timeout_ms)
                print(f"world_paused={paused}")
    finally:
        env.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
