"""Evaluate deterministic scripted grasp demos with repeatable metrics.

This script is a lightweight regression check for the current ROS 2 / Gazebo
task interface. It does not train a policy. It runs selected scripted profiles
through the same ArmGazeboEnv wrapper used by RL code, records task metrics, and
writes Markdown / JSON reports that can be committed with the project.
"""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Tuple

import numpy as np
import rclpy

try:
    from rl_training.arm_gazebo_env import ArmGazeboEnv
    from rl_training.scripted_grasp_demo import (
        assisted_final_hold,
        assisted_step,
        build_scripted_actions,
        set_world_paused,
        update_assisted_cube_pose,
    )
except ModuleNotFoundError:
    from arm_gazebo_env import ArmGazeboEnv
    from scripted_grasp_demo import (
        assisted_final_hold,
        assisted_step,
        build_scripted_actions,
        set_world_paused,
        update_assisted_cube_pose,
    )


@dataclass
class StepMetric:
    label: str
    reward: float
    ee_z: float
    cube_z: float
    distance: float
    gripper_closed: float
    gripper_opening: float
    success: float
    done: float


@dataclass
class ProfileSummary:
    profile: str
    steps: int
    passed: bool
    reason: str
    start_cube_z: float
    final_cube_z: float
    max_cube_z: float
    final_lift_height: float
    max_lift_height: float
    min_distance: float
    max_gripper_closed: float
    success_seen: bool
    done_seen: bool
    assisted_attach_acquired: bool


def metric_from_step(
    label: str,
    observation: np.ndarray,
    reward: float,
    info: Dict[str, object],
) -> StepMetric:
    evaluation = info.get("evaluation", {})
    if not isinstance(evaluation, dict):
        evaluation = {}

    def value(name: str, fallback: float = 0.0) -> float:
        raw = evaluation.get(name, fallback)
        try:
            return float(raw)
        except (TypeError, ValueError):
            return fallback

    return StepMetric(
        label=label,
        reward=float(reward),
        ee_z=float(observation[12]),
        cube_z=float(observation[15]),
        distance=value("task_distance", float(observation[19])),
        gripper_closed=value("gripper_closed"),
        gripper_opening=value("gripper_opening"),
        success=value("success"),
        done=value("done"),
    )


def summarize_profile(profile: str, records: List[StepMetric], attach_acquired: bool) -> ProfileSummary:
    if not records:
        raise RuntimeError(f"No records collected for profile: {profile}")

    start_cube_z = records[0].cube_z
    final_cube_z = records[-1].cube_z
    max_cube_z = max(record.cube_z for record in records)
    min_distance = min(record.distance for record in records)
    max_gripper_closed = max(record.gripper_closed for record in records)
    success_seen = any(record.success >= 1.0 for record in records)
    done_seen = any(record.done >= 1.0 for record in records)
    final_lift_height = final_cube_z - start_cube_z
    max_lift_height = max_cube_z - start_cube_z

    if profile == "lift_hold":
        checks = [
            (success_seen, "success signal observed"),
            (max_gripper_closed >= 0.75, "gripper closed at least 75%"),
            (attach_acquired, "assisted attach offset acquired"),
            (max_lift_height >= 0.12, "cube lifted at least 12 cm"),
            (final_lift_height >= 0.12, "cube still lifted at final frame"),
        ]
    else:
        checks = [
            (success_seen, "success signal observed"),
            (max_gripper_closed >= 0.75, "gripper closed at least 75%"),
            (min_distance <= 0.12, "end effector reached within 12 cm"),
        ]

    failed = [description for passed, description in checks if not passed]
    passed = len(failed) == 0
    reason = "all checks passed" if passed else "failed: " + "; ".join(failed)

    return ProfileSummary(
        profile=profile,
        steps=len(records),
        passed=passed,
        reason=reason,
        start_cube_z=start_cube_z,
        final_cube_z=final_cube_z,
        max_cube_z=max_cube_z,
        final_lift_height=final_lift_height,
        max_lift_height=max_lift_height,
        min_distance=min_distance,
        max_gripper_closed=max_gripper_closed,
        success_seen=success_seen,
        done_seen=done_seen,
        assisted_attach_acquired=attach_acquired,
    )


def run_profile(
    profile: str,
    seed: int,
    settle_time: float,
    final_hold_time: float,
    world_name: str,
    cube_name: str,
    gz_timeout_ms: int,
    assist_pulses: int,
    assist_pulse_dt: float,
    assist_z_bias: float,
) -> Tuple[ProfileSummary, List[StepMetric]]:
    set_world_paused(world_name, False, gz_timeout_ms)
    env = ArmGazeboEnv(require_cube_reset=True, settle_time=settle_time)
    records: List[StepMetric] = []
    attach_offset: Optional[np.ndarray] = None
    assisted_lift = profile == "lift_hold"

    try:
        observation, info = env.reset(seed=seed)
        records.append(metric_from_step("reset", observation, 0.0, info))

        for label, action_values in build_scripted_actions(profile):
            action = np.asarray(action_values, dtype=np.float32)
            if assisted_lift and attach_offset is not None and (
                label.startswith("lift") or label.startswith("hold_lift")
            ):
                observation, reward, terminated, truncated, info = assisted_step(
                    env,
                    action,
                    attach_offset,
                    world_name,
                    cube_name,
                    gz_timeout_ms,
                    settle_time,
                    assist_pulse_dt,
                    assist_z_bias,
                )
            else:
                observation, reward, terminated, truncated, info = env.step(action)

            del terminated, truncated
            evaluation = info.get("evaluation", {})
            if not isinstance(evaluation, dict):
                evaluation = {}

            if (
                assisted_lift
                and attach_offset is None
                and float(evaluation.get("success", 0.0)) >= 1.0
                and float(evaluation.get("gripper_closed", 0.0)) >= 0.75
            ):
                attach_offset = observation[13:16].astype(np.float64) - observation[10:13].astype(np.float64)

            if assisted_lift and attach_offset is not None and (
                label.startswith("lift") or label.startswith("hold_lift")
            ):
                observation, reward, done, info = update_assisted_cube_pose(
                    env,
                    observation,
                    attach_offset,
                    world_name,
                    cube_name,
                    gz_timeout_ms,
                    assist_pulses,
                    assist_pulse_dt,
                    assist_z_bias,
                )
                del done

            records.append(metric_from_step(label, observation, reward, info))

        if assisted_lift and attach_offset is not None and final_hold_time > 0.0:
            observation, reward, done, info = assisted_final_hold(
                env,
                attach_offset,
                world_name,
                cube_name,
                gz_timeout_ms,
                final_hold_time,
                assist_pulse_dt,
                assist_z_bias,
            )
            del done
            records.append(metric_from_step("final_hold", observation, reward, info))
    finally:
        env.close()

    set_world_paused(world_name, False, gz_timeout_ms)
    return summarize_profile(profile, records, attach_offset is not None), records


def format_float(value: float) -> str:
    return f"{value:.4f}"


def render_markdown(
    generated_at: str,
    command: str,
    summaries: Iterable[ProfileSummary],
    records_by_profile: Dict[str, List[StepMetric]],
) -> str:
    lines = [
        "# Scripted Demo Evaluation Report",
        "",
        f"Generated at: `{generated_at}`",
        "",
        "Command:",
        "",
        "```bash",
        command,
        "```",
        "",
        "## Summary",
        "",
        "| profile | pass | steps | min distance | max gripper closed | max lift height | final lift height | reason |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |",
    ]

    for summary in summaries:
        lines.append(
            "| {profile} | {passed} | {steps} | {min_distance} | {max_gripper_closed} | "
            "{max_lift_height} | {final_lift_height} | {reason} |".format(
                profile=summary.profile,
                passed="yes" if summary.passed else "no",
                steps=summary.steps,
                min_distance=format_float(summary.min_distance),
                max_gripper_closed=format_float(summary.max_gripper_closed),
                max_lift_height=format_float(summary.max_lift_height),
                final_lift_height=format_float(summary.final_lift_height),
                reason=summary.reason,
            )
        )

    lines.extend(
        [
            "",
            "## Interpretation",
            "",
            "- `pinch` is a close-only regression check: it verifies the arm reaches the cube area and the gripper closes.",
            "- `lift_hold` is a visual engineering demo: after a grasp-like success signal, the script uses assisted Gazebo pose updates to lift and hold the cube.",
            "- These metrics validate the current ROS/Gazebo/RL interface and scripted demo path. They do not prove a learned or fully contact-physical grasp.",
            "",
            "## Per-Step Metrics",
        ]
    )

    for profile, records in records_by_profile.items():
        lines.extend(
            [
                "",
                f"### `{profile}`",
                "",
                "| label | reward | ee z | cube z | distance | gripper closed | success | done |",
                "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
            ]
        )
        for record in records:
            lines.append(
                "| {label} | {reward} | {ee_z} | {cube_z} | {distance} | {gripper_closed} | {success} | {done} |".format(
                    label=record.label,
                    reward=format_float(record.reward),
                    ee_z=format_float(record.ee_z),
                    cube_z=format_float(record.cube_z),
                    distance=format_float(record.distance),
                    gripper_closed=format_float(record.gripper_closed),
                    success=format_float(record.success),
                    done=format_float(record.done),
                )
            )

    lines.append("")
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--profiles", nargs="+", default=["pinch", "lift_hold"], choices=["pinch", "lift_hold", "compact", "wide"])
    parser.add_argument("--seed", type=int, default=101)
    parser.add_argument("--settle-time", type=float, default=0.4)
    parser.add_argument("--final-hold-time", type=float, default=1.0)
    parser.add_argument("--world-name", default="pick_place_world")
    parser.add_argument("--cube-name", default="target_cube")
    parser.add_argument("--gz-timeout-ms", type=int, default=2000)
    parser.add_argument("--assist-pulses", type=int, default=3)
    parser.add_argument("--assist-pulse-dt", type=float, default=0.04)
    parser.add_argument("--assist-z-bias", type=float, default=0.06)
    parser.add_argument("--output", default="rl_training/scripted_demo_eval_report.md")
    parser.add_argument("--json-output", default="rl_training/scripted_demo_eval_report.json")
    args = parser.parse_args()

    generated_at = datetime.now(timezone.utc).replace(microsecond=0).isoformat()
    command = (
        "python3 rl_training/evaluate_scripted_demo.py "
        "--profiles {profiles} --settle-time {settle_time} "
        "--final-hold-time {final_hold_time}"
    ).format(
        profiles=" ".join(args.profiles),
        settle_time=args.settle_time,
        final_hold_time=args.final_hold_time,
    )

    summaries: List[ProfileSummary] = []
    records_by_profile: Dict[str, List[StepMetric]] = {}

    try:
        for index, profile in enumerate(args.profiles):
            summary, records = run_profile(
                profile=profile,
                seed=args.seed + index,
                settle_time=args.settle_time,
                final_hold_time=args.final_hold_time,
                world_name=args.world_name,
                cube_name=args.cube_name,
                gz_timeout_ms=args.gz_timeout_ms,
                assist_pulses=args.assist_pulses,
                assist_pulse_dt=args.assist_pulse_dt,
                assist_z_bias=args.assist_z_bias,
            )
            summaries.append(summary)
            records_by_profile[profile] = records
            print(
                "profile={profile} passed={passed} min_distance={min_distance:.4f} "
                "max_gripper_closed={max_gripper_closed:.4f} max_lift_height={max_lift_height:.4f} "
                "final_lift_height={final_lift_height:.4f} reason={reason}".format(
                    profile=summary.profile,
                    passed=summary.passed,
                    min_distance=summary.min_distance,
                    max_gripper_closed=summary.max_gripper_closed,
                    max_lift_height=summary.max_lift_height,
                    final_lift_height=summary.final_lift_height,
                    reason=summary.reason,
                )
            )
    finally:
        if rclpy.ok():
            rclpy.shutdown()

    markdown = render_markdown(generated_at, command, summaries, records_by_profile)
    Path(args.output).write_text(markdown, encoding="utf-8")

    payload = {
        "generated_at": generated_at,
        "command": command,
        "summaries": [asdict(summary) for summary in summaries],
        "records": {
            profile: [asdict(record) for record in records]
            for profile, records in records_by_profile.items()
        },
    }
    Path(args.json_output).write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")

    if not all(summary.passed for summary in summaries):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
