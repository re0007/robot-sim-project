#!/usr/bin/env python3
"""Apply the virtual base-yaw command to the Gazebo robot model pose.

This is a compatibility bridge for the contact-physics prototype: the cube is
never teleported during grasp/carry, while the robot base yaw is applied as a
smooth model yaw because the current GazeboSystem does not expose newly added
root-side yaw joints as ros2_control command interfaces.
"""

from __future__ import annotations

import math
import subprocess
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class BaseYawModelController(Node):
    def __init__(self) -> None:
        super().__init__("base_yaw_model_controller")
        self.world_name = self.declare_parameter("world_name", "pick_place_world").value
        self.model_name = self.declare_parameter("model_name", "robot_arm").value
        self.timeout_ms = int(self.declare_parameter("timeout_ms", 1000).value)
        self.update_period = float(self.declare_parameter("update_period", 0.05).value)
        self.last_yaw: Optional[float] = None
        self.last_update = 0.0
        self.subscription = self.create_subscription(
            Float64MultiArray, "/arm_task/commanded_state", self._on_commanded_state, 10)
        self.get_logger().info("Base yaw model controller ready")

    def _on_commanded_state(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 1:
            return
        now = time.monotonic()
        yaw = float(msg.data[0])
        if self.last_yaw is not None and abs(yaw - self.last_yaw) < 0.002:
            return
        if now - self.last_update < self.update_period:
            return
        self.last_yaw = yaw
        self.last_update = now
        self._set_robot_yaw(yaw)

    def _set_robot_yaw(self, yaw: float) -> None:
        half = 0.5 * yaw
        request = (
            f'name: "{self.model_name}" '
            "position { x: 0 y: 0 z: 0 } "
            f"orientation {{ z: {math.sin(half)} w: {math.cos(half)} }}"
        )
        subprocess.run(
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


def main() -> None:
    rclpy.init()
    node = BaseYawModelController()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
