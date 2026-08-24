#!/usr/bin/env python3
"""High-level color sorting state machine for the first embodied-AI demo."""

from __future__ import annotations

import json
import time
from dataclasses import dataclass
from typing import Dict, List, Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger


COLORS = ["red", "blue", "green"]
COLOR_ID = {color: index for index, color in enumerate(COLORS)}
STAGES = {
    "detect": 0,
    "select_block": 1,
    "reach": 2,
    "grasp": 3,
    "lift": 4,
    "move_to_basket": 5,
    "release": 6,
    "verify": 7,
    "done": 8,
}
DEFAULT_BLOCKS = {
    "red": (0.62, -0.18, 1.00),
    "blue": (0.62, 0.00, 1.00),
    "green": (0.62, 0.18, 1.00),
}
BASKETS = {
    "red": (1.08, 0.22, 1.05),
    "blue": (1.08, -0.22, 1.05),
    "green": (1.08, 0.00, 1.05),
}


@dataclass
class Detection:
    color: str
    world_x: float
    world_y: float
    world_z: float
    confidence: float


class SortingTaskManager(Node):
    def __init__(self) -> None:
        super().__init__("sorting_task_manager")
        self.stage_timeout = float(self.declare_parameter("stage_timeout", 2.0).value)
        self.reach_distance = float(self.declare_parameter("reach_distance", 0.30).value)
        self.gripper_closed_threshold = float(
            self.declare_parameter("gripper_closed_threshold", 0.72).value)
        self.lift_height = float(self.declare_parameter("lift_height", 0.08).value)
        self.grasp_hold_seconds = float(
            self.declare_parameter("grasp_hold_seconds", 1.15).value)
        self.lift_hold_seconds = float(
            self.declare_parameter("lift_hold_seconds", 1.20).value)
        self.move_hold_seconds = float(
            self.declare_parameter("move_hold_seconds", 2.05).value)
        self.release_hold_seconds = float(
            self.declare_parameter("release_hold_seconds", 1.60).value)
        self.verify_hold_seconds = float(
            self.declare_parameter("verify_hold_seconds", 0.70).value)
        self.require_contact_for_grasp = bool(
            self.declare_parameter("require_contact_for_grasp", True).value)
        self.use_fixed_block_positions = bool(
            self.declare_parameter("use_fixed_block_positions", False).value)

        self.detections: Dict[str, Detection] = {}
        self.live_block_poses: Dict[str, Detection] = {}
        self.observation: Optional[List[float]] = None
        self.contact_state = {"left_contact": False, "right_contact": False, "both_contact": False}
        self.completed = {color: False for color in COLORS}
        self.active_color: Optional[str] = None
        self.locked_detection: Optional[Detection] = None
        self.stage = "detect"
        self.stage_started = time.monotonic()
        self.grasp_closed_since: Optional[float] = None

        self.target_pub = self.create_publisher(
            Float64MultiArray, "/color_sorting/active_target", 10)
        self.state_pub = self.create_publisher(String, "/color_sorting/state", 10)
        self.detection_sub = self.create_subscription(
            String, "/color_sorting/detections_json", self._on_detections, 10)
        self.observation_sub = self.create_subscription(
            Float64MultiArray, "/arm_task/observation", self._on_observation, 10)
        self.contact_sub = self.create_subscription(
            String, "/color_sorting/contact_state", self._on_contact_state, 10)
        self.red_pose_sub = self.create_subscription(
            Float64MultiArray, "/color_sorting/red_cube_pose",
            lambda msg: self._on_cube_pose("red", msg), 10)
        self.blue_pose_sub = self.create_subscription(
            Float64MultiArray, "/color_sorting/blue_cube_pose",
            lambda msg: self._on_cube_pose("blue", msg), 10)
        self.green_pose_sub = self.create_subscription(
            Float64MultiArray, "/color_sorting/green_cube_pose",
            lambda msg: self._on_cube_pose("green", msg), 10)
        self.reset_service = self.create_service(
            Trigger, "/color_sorting/reset", self._handle_reset)
        self.timer = self.create_timer(0.1, self._tick)
        self.get_logger().info("Sorting task manager ready: /color_sorting/active_target")

    def _handle_reset(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        self.completed = {color: False for color in COLORS}
        self.active_color = None
        self.locked_detection = None
        self.stage = "detect"
        self.stage_started = time.monotonic()
        self.grasp_closed_since = None
        response.success = True
        response.message = "color sorting task reset"
        return response

    def _on_detections(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        for item in payload.get("detections", []):
            color = item.get("color")
            if color in COLORS:
                self.detections[color] = Detection(
                    color=color,
                    world_x=float(item.get("world_x", DEFAULT_BLOCKS[color][0])),
                    world_y=float(item.get("world_y", DEFAULT_BLOCKS[color][1])),
                    world_z=float(item.get("world_z", DEFAULT_BLOCKS[color][2])),
                    confidence=float(item.get("confidence", 0.0)),
                )

    def _on_observation(self, msg: Float64MultiArray) -> None:
        self.observation = list(msg.data)

    def _on_cube_pose(self, color: str, msg: Float64MultiArray) -> None:
        if len(msg.data) < 3:
            return
        confidence = self.detections[color].confidence if color in self.detections else 0.0
        self.live_block_poses[color] = Detection(
            color=color,
            world_x=float(msg.data[0]),
            world_y=float(msg.data[1]),
            world_z=float(msg.data[2]),
            confidence=confidence,
        )

    def _on_contact_state(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        self.contact_state = {
            "left_contact": bool(payload.get("left_contact", False)),
            "right_contact": bool(payload.get("right_contact", False)),
            "both_contact": bool(payload.get("both_contact", False)),
        }

    def _tick(self) -> None:
        self._advance()
        self._publish()

    def _advance(self) -> None:
        if all(self.completed.values()):
            self._set_stage("done")
            return

        if self.stage == "detect":
            self.active_color = self._select_next_color()
            if self.active_color is not None:
                self.locked_detection = self._latest_detection(self.active_color)
                self._set_stage("select_block")
            return

        if self.stage == "select_block":
            self._set_stage("reach")
            return

        elapsed = time.monotonic() - self.stage_started
        gripper_closed = self._gripper_closed()
        if self.stage == "reach" and self._distance_to_active() < self.reach_distance:
            self._set_stage("grasp")
        elif (
            self.stage == "grasp"
            and gripper_closed >= self.gripper_closed_threshold
            and self._grasp_contact_ok()
            and self._grasp_closed_elapsed() > self.grasp_hold_seconds
        ):
            self._set_stage("lift")
        elif (
            self.stage == "lift"
            and gripper_closed >= self.gripper_closed_threshold
            and elapsed > self.lift_hold_seconds
        ):
            self._set_stage("move_to_basket")
        elif (
            self.stage == "move_to_basket"
            and elapsed > self.move_hold_seconds
            and gripper_closed >= self.gripper_closed_threshold
        ):
            self._set_stage("release")
        elif (
            self.stage == "release"
            and self._gripper_open()
            and not self.contact_state.get("both_contact", False)
            and elapsed > self.release_hold_seconds
        ):
            self._set_stage("verify")
        elif self.stage == "verify" and elapsed > self.verify_hold_seconds:
            if self.active_color is not None:
                self.completed[self.active_color] = True
            self.active_color = None
            self.locked_detection = None
            self._set_stage("detect")

    def _set_stage(self, stage: str) -> None:
        if self.stage != stage:
            self.stage = stage
            self.stage_started = time.monotonic()
            self.grasp_closed_since = None

    def _grasp_closed_elapsed(self) -> float:
        if self.grasp_closed_since is None:
            self.grasp_closed_since = time.monotonic()
            return 0.0
        return time.monotonic() - self.grasp_closed_since

    def _grasp_contact_ok(self) -> bool:
        if not self.require_contact_for_grasp:
            return True
        return bool(self.contact_state.get("both_contact", False))

    def _select_next_color(self) -> Optional[str]:
        for color in COLORS:
            if not self.completed[color]:
                return color
        return None

    def _active_detection(self) -> Optional[Detection]:
        if self.active_color is None:
            return None
        if (
            self.use_fixed_block_positions
            and self.locked_detection is not None
            and self.locked_detection.color == self.active_color
        ):
            return self.locked_detection
        if (
            self.stage in ("select_block", "reach", "grasp")
            and self.locked_detection is not None
            and self.locked_detection.color == self.active_color
        ):
            return self.locked_detection
        return self._latest_detection(self.active_color)

    def _latest_detection(self, color: str) -> Detection:
        if self.use_fixed_block_positions:
            x, y, z = DEFAULT_BLOCKS[color]
            confidence = self.detections[color].confidence if color in self.detections else 0.0
            return Detection(color, x, y, z, confidence)
        if color in self.live_block_poses:
            return self.live_block_poses[color]
        if color in self.detections:
            return self.detections[color]
        x, y, z = DEFAULT_BLOCKS[color]
        return Detection(color, x, y, z, 0.0)

    def _distance_to_active(self) -> float:
        if self.observation is None:
            return 999.0
        detection = self._active_detection()
        if detection is None:
            return 999.0
        dx = detection.world_x - self.observation[12]
        dy = detection.world_y - self.observation[13]
        dz = detection.world_z - self.observation[14]
        return float((dx * dx + dy * dy + dz * dz) ** 0.5)

    def _gripper_closed(self) -> float:
        if self.observation is None:
            return 0.0
        opening = 0.5 * (abs(self.observation[4]) + abs(self.observation[5]))
        return max(0.0, min(1.0, 1.0 - opening / 0.04))

    def _gripper_open(self) -> bool:
        return self._gripper_closed() < 0.35

    def _active_cube_lifted(self) -> bool:
        detection = self._active_detection()
        return detection is not None and detection.world_z >= 1.0 + self.lift_height

    def _publish(self) -> None:
        detection = self._active_detection()
        msg = Float64MultiArray()
        if detection is None:
            msg.data = [-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, float(STAGES[self.stage]), *self._completed_flags()]
        else:
            basket = BASKETS[detection.color]
            msg.data = [
                float(COLOR_ID[detection.color]),
                detection.world_x,
                detection.world_y,
                detection.world_z,
                basket[0],
                basket[1],
                basket[2],
                float(STAGES[self.stage]),
                *self._completed_flags(),
            ]
        self.target_pub.publish(msg)

        state = String()
        state.data = json.dumps({
            "active_color": self.active_color,
            "stage": self.stage,
            "stage_id": STAGES[self.stage],
            "completed": self.completed,
            "contact": self.contact_state,
            "distance": self._distance_to_active(),
            "gripper_closed": self._gripper_closed(),
        }, sort_keys=True)
        self.state_pub.publish(state)

    def _completed_flags(self) -> List[float]:
        return [1.0 if self.completed[color] else 0.0 for color in COLORS]


def main() -> None:
    rclpy.init()
    node = SortingTaskManager()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
