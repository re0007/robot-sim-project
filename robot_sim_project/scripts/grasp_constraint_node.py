#!/usr/bin/env python3
"""Engineering grasp constraint for the first color sorting framework.

This node keeps the active cube near the end-effector after a grasp-like state.
It is a temporary task-layer constraint, not a contact-physics grasp proof.
"""

from __future__ import annotations

import math
import subprocess
import time
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String


MODEL_BY_ID = {0: "target_cube", 1: "target_cube_blue", 2: "target_cube_green"}
STAGE = {
    "grasp": 3,
    "lift": 4,
    "move_to_basket": 5,
    "release": 6,
    "verify": 7,
}


class GraspConstraintNode(Node):
    def __init__(self) -> None:
        super().__init__("grasp_constraint_node")
        self.world_name = self.declare_parameter("world_name", "pick_place_world").value
        self.timeout_ms = int(self.declare_parameter("timeout_ms", 2000).value)
        self.attach_distance = float(self.declare_parameter("attach_distance", 0.22).value)
        self.attach_closed = float(self.declare_parameter("attach_closed", 0.70).value)
        self.pinch_hold_seconds = float(
            self.declare_parameter("pinch_hold_seconds", 0.8).value)
        self.move_duration = float(self.declare_parameter("move_duration", 1.6).value)
        self.release_hover_seconds = float(
            self.declare_parameter("release_hover_seconds", 0.55).value)
        self.release_drop_seconds = float(
            self.declare_parameter("release_drop_seconds", 0.75).value)
        self.pinch_tip_backoff = float(self.declare_parameter("pinch_tip_backoff", 0.10).value)
        self.pinch_z_bias = float(self.declare_parameter("pinch_z_bias", 0.015).value)
        self.pinch_blend_seconds = float(
            self.declare_parameter("pinch_blend_seconds", 0.35).value)

        self.observation: Optional[List[float]] = None
        self.active_target: Optional[List[float]] = None
        self.attached_model: Optional[str] = None
        self.attach_time = 0.0
        self.last_set_pose = 0.0
        self.last_pose: Optional[Tuple[float, float, float]] = None
        self.move_start_time: Optional[float] = None
        self.move_start_pose: Optional[Tuple[float, float, float]] = None
        self.release_start_time: Optional[float] = None
        self.attach_start_pose: Optional[Tuple[float, float, float]] = None
        self.pinch_y = 0.0
        self.constraint_phase = "idle"

        self.observation_sub = self.create_subscription(
            Float64MultiArray, "/arm_task/observation", self._on_observation, 10)
        self.target_sub = self.create_subscription(
            Float64MultiArray, "/color_sorting/active_target", self._on_target, 10)
        self.state_pub = self.create_publisher(String, "/color_sorting/grasp_constraint_state", 10)
        self.timer = self.create_timer(0.05, self._tick)
        self.get_logger().info("Grasp constraint node ready")

    def _on_observation(self, msg: Float64MultiArray) -> None:
        self.observation = list(msg.data)

    def _on_target(self, msg: Float64MultiArray) -> None:
        if len(msg.data) >= 11:
            self.active_target = list(msg.data)

    def _tick(self) -> None:
        if self.observation is None or self.active_target is None:
            return

        color_id = int(self.active_target[0])
        stage = int(self.active_target[7])
        model = MODEL_BY_ID.get(color_id)
        if model is None:
            if self.attached_model is not None:
                self._clear_attachment("target_cleared")
            return
        if self.attached_model is not None and self.attached_model != model:
            self._clear_attachment("active_target_changed")

        if self.attached_model is None and self._should_attach(model, stage):
            self._attach(model)

        if self.attached_model is not None:
            if stage >= STAGE["release"]:
                self._release_sequence()
            elif self._gripper_closed() < 0.30:
                self._clear_attachment("gripper_opened")
            else:
                self._hold_attached(stage)
        self._publish_state(stage)

    def _should_attach(self, model: str, stage: int) -> bool:
        if stage < STAGE["grasp"]:
            return False
        if self._gripper_closed() < self.attach_closed:
            return False
        return self._distance_to_target() < self.attach_distance and self.attached_model in (None, model)

    def _attach(self, model: str) -> None:
        now = time.monotonic()
        self.attached_model = model
        self.attach_time = now
        self.last_pose = None
        self.move_start_time = None
        self.move_start_pose = None
        self.release_start_time = None
        self.attach_start_pose = tuple(self.active_target[1:4]) if self.active_target else None
        self.pinch_y = float(self.active_target[2]) if self.active_target else 0.0
        self.constraint_phase = "pinched_hold"
        self.get_logger().info(f"Attached {model} for assisted visual pinch hold")

    def _clear_attachment(self, reason: str) -> None:
        if self.attached_model is not None:
            self.get_logger().info(f"Cleared {self.attached_model}: {reason}")
        self.attached_model = None
        self.attach_time = 0.0
        self.last_pose = None
        self.move_start_time = None
        self.move_start_pose = None
        self.release_start_time = None
        self.attach_start_pose = None
        self.pinch_y = 0.0
        self.constraint_phase = "idle"

    def _hold_attached(self, stage: int) -> None:
        if self.attached_model is None or self.active_target is None:
            return
        now = time.monotonic()
        if now - self.last_set_pose < 0.05:
            return
        self.last_set_pose = now

        if stage >= STAGE["move_to_basket"]:
            pose = self._move_to_basket_pose(now)
        else:
            pose = self._pinch_pose(now)
            if now - self.attach_time < self.pinch_hold_seconds:
                self.constraint_phase = "pinched_hold"
            else:
                self.constraint_phase = "carry_ready"
        self.last_pose = pose
        self._set_pose(self.attached_model, pose)

    def _release_sequence(self) -> None:
        if self.attached_model is None or self.active_target is None:
            return
        now = time.monotonic()
        if self.release_start_time is None:
            self.release_start_time = now
        if now - self.last_set_pose < 0.05:
            return
        self.last_set_pose = now

        elapsed = now - self.release_start_time
        basket = self.active_target[4:7]
        hover = (basket[0], basket[1], max(1.16, basket[2] + 0.12))
        drop = (basket[0], basket[1], 1.04)
        if elapsed < self.release_hover_seconds:
            self.constraint_phase = "release_hover"
            pose = hover
        elif elapsed < self.release_hover_seconds + self.release_drop_seconds:
            alpha = (elapsed - self.release_hover_seconds) / max(0.001, self.release_drop_seconds)
            self.constraint_phase = "release_drop"
            pose = self._lerp_pose(hover, drop, self._smooth_step(alpha))
        else:
            self.constraint_phase = "released_hold"
            pose = drop

        self.last_pose = pose
        self._set_pose(self.attached_model, pose)

    def _raw_pinch_pose(self) -> Tuple[float, float, float]:
        ee = self._ee()
        direction_x, direction_z = self._tool_direction()
        return (
            ee[0] - self.pinch_tip_backoff * direction_x,
            self.pinch_y,
            ee[2] - self.pinch_tip_backoff * direction_z + self.pinch_z_bias,
        )

    def _pinch_pose(self, now: float) -> Tuple[float, float, float]:
        target = self._raw_pinch_pose()
        if self.attach_start_pose is None or self.attach_time <= 0.0:
            return target
        alpha = min(1.0, max(0.0, (now - self.attach_time) / max(0.001, self.pinch_blend_seconds)))
        return self._lerp_pose(self.attach_start_pose, target, self._smooth_step(alpha))

    def _move_to_basket_pose(self, now: float) -> Tuple[float, float, float]:
        if self.active_target is None:
            return self.last_pose if self.last_pose is not None else self._pinch_pose(now)
        if self.move_start_time is None:
            self.move_start_time = now
            self.move_start_pose = self.last_pose if self.last_pose is not None else self._pinch_pose(now)

        basket = self.active_target[4:7]
        target = (basket[0], basket[1], max(1.16, basket[2] + 0.12))
        start = self.move_start_pose if self.move_start_pose is not None else self._pinch_pose(now)
        alpha = min(1.0, max(0.0, (now - self.move_start_time) / max(0.001, self.move_duration)))
        self.constraint_phase = "carry_to_basket"
        return self._lerp_pose(start, target, self._smooth_step(alpha))

    def _tool_direction(self) -> Tuple[float, float]:
        assert self.observation is not None
        theta = self.observation[1] + self.observation[2] + self.observation[3]
        return (math.sin(theta), math.cos(theta))

    @staticmethod
    def _smooth_step(alpha: float) -> float:
        alpha = min(1.0, max(0.0, alpha))
        return alpha * alpha * (3.0 - 2.0 * alpha)

    @staticmethod
    def _lerp_pose(
        start: Tuple[float, float, float],
        end: Tuple[float, float, float],
        alpha: float,
    ) -> Tuple[float, float, float]:
        return (
            start[0] + (end[0] - start[0]) * alpha,
            start[1] + (end[1] - start[1]) * alpha,
            start[2] + (end[2] - start[2]) * alpha,
        )

    def _distance_to_target(self) -> float:
        ee = self._ee()
        target = self.active_target[1:4]
        dx = target[0] - ee[0]
        dy = target[1] - ee[1]
        dz = target[2] - ee[2]
        return float((dx * dx + dy * dy + dz * dz) ** 0.5)

    def _ee(self) -> Tuple[float, float, float]:
        assert self.observation is not None
        return (self.observation[12], self.observation[13], self.observation[14])

    def _gripper_closed(self) -> float:
        assert self.observation is not None
        opening = 0.5 * (abs(self.observation[4]) + abs(self.observation[5]))
        return max(0.0, min(1.0, 1.0 - opening / 0.04))

    def _set_pose(self, model_name: str, pose: Tuple[float, float, float]) -> bool:
        request = (
            f'name: "{model_name}" '
            f"position {{ x: {pose[0]} y: {pose[1]} z: {pose[2]} }} "
            "orientation { w: 1 }"
        )
        result = subprocess.run(
            [
                "gz",
                "service",
                "-s",
                f"/world/{self.world_name}/set_pose",
                "--reqtype",
                "gz.msgs.Pose",
                "--reptype",
                "gz.msgs.Boolean",
                "--timeout",
                str(self.timeout_ms),
                "--req",
                request,
            ],
            check=False,
            capture_output=True,
            text=True,
            timeout=max(1.0, self.timeout_ms / 1000.0 + 1.0),
        )
        return result.returncode == 0 and "data: true" in ((result.stdout or "") + (result.stderr or ""))

    def _publish_state(self, stage: int) -> None:
        msg = String()
        msg.data = (
            f"attached_model={self.attached_model or 'none'} "
            f"phase={self.constraint_phase} "
            f"stage={stage} distance={self._distance_to_target():.4f} "
            f"gripper_closed={self._gripper_closed():.4f}"
        )
        self.state_pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = GraspConstraintNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
