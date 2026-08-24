#!/usr/bin/env python3
"""Reset the three colored sorting cubes through Gazebo set_pose."""

from __future__ import annotations

import subprocess
from typing import Dict, Tuple

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


DEFAULT_CUBE_POSES: Dict[str, Tuple[float, float, float]] = {
    "target_cube": (0.62, -0.18, 1.00),
    "target_cube_blue": (0.62, 0.00, 1.00),
    "target_cube_green": (0.62, 0.18, 1.00),
}


class ColorSortingSceneResetService(Node):
    def __init__(self) -> None:
        super().__init__("color_sorting_scene_reset_service")
        self.world_name = self.declare_parameter("world_name", "pick_place_world").value
        self.timeout_ms = int(self.declare_parameter("timeout_ms", 2000).value)
        self.service = self.create_service(
            Trigger, "/color_sorting/reset_scene", self._handle_reset)
        self.get_logger().info("Color sorting scene reset ready: /color_sorting/reset_scene")

    def _handle_reset(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        failures = []
        for model_name, pose in DEFAULT_CUBE_POSES.items():
            if not self._set_pose(model_name, pose):
                failures.append(model_name)
        response.success = len(failures) == 0
        response.message = "reset colored cubes" if response.success else f"failed: {failures}"
        return response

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
        output = (result.stdout or "") + (result.stderr or "")
        ok = result.returncode == 0 and "data: true" in output
        if not ok:
            self.get_logger().warning(f"Failed to reset {model_name}: {output.strip()}")
        return ok


def main() -> None:
    rclpy.init()
    node = ColorSortingSceneResetService()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
