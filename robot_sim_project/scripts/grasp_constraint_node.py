#!/usr/bin/env python3
"""Engineering grasp constraint for the first color sorting framework.

This node keeps the active cube near the end-effector after a grasp-like state.
It is a temporary task-layer constraint, not a contact-physics grasp proof.
"""

from __future__ import annotations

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
        self.hold_z_bias = float(self.declare_parameter("hold_z_bias", 0.06).value)

        self.observation: Optional[List[float]] = None
        self.active_target: Optional[List[float]] = None
        self.attached_model: Optional[str] = None
        self.attach_offset: Optional[Tuple[float, float, float]] = None
        self.last_set_pose = 0.0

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
            return

        if self.attached_model is None and self._should_attach(model, stage):
            self._attach(model)

        if self.attached_model is not None:
            if stage >= STAGE["release"] or self._gripper_closed() < 0.30:
                self._release()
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
        ee = self._ee()
        block = self.active_target[1:4]
        self.attached_model = model
        self.attach_offset = (block[0] - ee[0], block[1] - ee[1], block[2] - ee[2])
        self.get_logger().info(f"Attached {model} with offset {self.attach_offset}")

    def _release(self) -> None:
        if self.attached_model is not None and self.active_target is not None:
            basket = self.active_target[4:7]
            self._set_pose(self.attached_model, (basket[0], basket[1], 1.04))
            self.get_logger().info(f"Released {self.attached_model} into basket")
        self.attached_model = None
        self.attach_offset = None

    def _hold_attached(self, stage: int) -> None:
        if self.attached_model is None or self.attach_offset is None or self.active_target is None:
            return
        now = time.monotonic()
        if now - self.last_set_pose < 0.05:
            return
        self.last_set_pose = now
        ee = self._ee()
        if stage >= STAGE["move_to_basket"]:
            basket = self.active_target[4:7]
            pose = (basket[0], basket[1], max(1.14, basket[2] + 0.10))
        else:
            pose = (
                ee[0] + self.attach_offset[0],
                ee[1] + self.attach_offset[1],
                ee[2] + self.attach_offset[2] + self.hold_z_bias,
            )
        self._set_pose(self.attached_model, pose)

    def _distance_to_target(self) -> float:
        ee = self._ee()
        target = self.active_target[1:4]
        dx = target[0] - ee[0]
        dy = target[1] - ee[1]
        dz = target[2] - ee[2]
        return float((dx * dx + dy * dy + dz * dz) ** 0.5)

    def _ee(self) -> Tuple[float, float, float]:
        assert self.observation is not None
        return (self.observation[10], self.observation[11], self.observation[12])

    def _gripper_closed(self) -> float:
        assert self.observation is not None
        opening = 0.5 * (abs(self.observation[3]) + abs(self.observation[4]))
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
