#!/usr/bin/env python3
"""Reset the Gazebo target cube pose through gz service."""

from __future__ import annotations

import os
import shlex
import subprocess
from typing import Tuple

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


class CubeResetService(Node):
    """Expose a ROS Trigger service that restores the Gazebo cube pose."""

    def __init__(self) -> None:
        super().__init__("cube_reset_service")

        self.world_name = self.declare_parameter("world_name", "pick_place_world").value
        self.cube_name = self.declare_parameter("cube_name", "target_cube").value
        self.cube_x = float(self.declare_parameter("cube_x", 0.65).value)
        self.cube_y = float(self.declare_parameter("cube_y", 0.0).value)
        self.cube_z = float(self.declare_parameter("cube_z", 1.00).value)
        self.timeout_ms = int(self.declare_parameter("timeout_ms", 2000).value)

        self.service = self.create_service(
            Trigger, "/arm_task/reset_cube", self._handle_reset)

        self.get_logger().info(
            "Cube reset service ready: /arm_task/reset_cube -> "
            f"{self.cube_name} at ({self.cube_x:.3f}, {self.cube_y:.3f}, {self.cube_z:.3f})"
        )

    def _handle_reset(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        del request
        ok, message = self._set_cube_pose()
        response.success = ok
        response.message = message
        return response

    def _set_cube_pose(self) -> Tuple[bool, str]:
        request = (
            f'name: "{self.cube_name}" '
            f"position {{ x: {self.cube_x} y: {self.cube_y} z: {self.cube_z} }} "
            "orientation { w: 1 }"
        )
        service_name = f"/world/{self.world_name}/set_pose"

        direct_cmd = [
            "gz",
            "service",
            "-s",
            service_name,
            "--reqtype",
            "gz.msgs.Pose",
            "--reptype",
            "gz.msgs.Boolean",
            "--timeout",
            str(self.timeout_ms),
            "--req",
            request,
        ]

        try:
            result = subprocess.run(
                direct_cmd,
                check=False,
                capture_output=True,
                text=True,
                timeout=max(1.0, self.timeout_ms / 1000.0 + 1.0),
            )
        except FileNotFoundError:
            result = self._run_with_sourced_environment(service_name, request)
        except subprocess.TimeoutExpired:
            return False, f"Timed out calling Gazebo service {service_name}"

        output = (result.stdout or "") + (result.stderr or "")
        if result.returncode == 0 and "data: true" in output:
            return True, f"Reset {self.cube_name} pose through {service_name}"

        self.get_logger().warning(
            "Gazebo cube reset failed with return code %s: %s",
            result.returncode,
            output.strip(),
        )
        return False, output.strip() or f"Gazebo service failed: {service_name}"

    def _run_with_sourced_environment(
        self,
        service_name: str,
        request: str,
    ) -> subprocess.CompletedProcess[str]:
        setup_file = os.environ.get("ROS_SETUP_FILE", "/opt/ros/lyrical/setup.bash")
        command = (
            f"source {shlex.quote(setup_file)} && "
            "gz service "
            f"-s {shlex.quote(service_name)} "
            "--reqtype gz.msgs.Pose "
            "--reptype gz.msgs.Boolean "
            f"--timeout {self.timeout_ms} "
            f"--req {shlex.quote(request)}"
        )
        return subprocess.run(
            ["bash", "-lc", command],
            check=False,
            capture_output=True,
            text=True,
            timeout=max(1.0, self.timeout_ms / 1000.0 + 1.0),
        )


def main() -> None:
    rclpy.init()
    node = CubeResetService()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
