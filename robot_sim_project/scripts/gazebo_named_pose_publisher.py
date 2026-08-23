#!/usr/bin/env python3
"""Publish a named Gazebo entity pose as a small ROS 2 Float64MultiArray.

This node is a lightweight bridge for environments where Gazebo Transport C++
development headers are not installed. It reads `gz topic -e` text output,
keeps the entity name, and publishes the selected entity position to ROS 2.
"""

from __future__ import annotations

import subprocess
from typing import Dict, Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class GazeboNamedPosePublisher(Node):
    def __init__(self) -> None:
        super().__init__("gazebo_named_pose_publisher")
        self.world_pose_topic = self.declare_parameter(
            "world_pose_topic", "/world/pick_place_world/pose/info"
        ).value
        self.target_entity_name = self.declare_parameter(
            "target_entity_name", "target_cube"
        ).value
        self.output_topic = self.declare_parameter(
            "output_topic", "/arm_task/target_cube_pose"
        ).value

        self.publisher = self.create_publisher(Float64MultiArray, self.output_topic, 10)
        self.get_logger().info(
            f"Publishing Gazebo entity '{self.target_entity_name}' pose from "
            f"{self.world_pose_topic} to {self.output_topic}"
        )

    def run(self) -> None:
        process = subprocess.Popen(
            ["gz", "topic", "-e", "-t", self.world_pose_topic],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )

        try:
            self._parse_stream(process)
        finally:
            process.terminate()

    def _parse_stream(self, process: subprocess.Popen[str]) -> None:
        in_pose = False
        in_position = False
        depth = 0
        current_name: Optional[str] = None
        position: Dict[str, float] = {"x": 0.0, "y": 0.0, "z": 0.0}

        assert process.stdout is not None
        for raw_line in process.stdout:
            if not rclpy.ok():
                break

            line = raw_line.strip()
            if line == "pose {":
                in_pose = True
                in_position = False
                depth = 1
                current_name = None
                position = {"x": 0.0, "y": 0.0, "z": 0.0}
                continue

            if not in_pose:
                rclpy.spin_once(self, timeout_sec=0.0)
                continue

            if line == "position {":
                in_position = True
                depth += 1
                continue

            if line.endswith("{"):
                depth += 1
                continue

            if line == "}":
                if in_position and depth == 2:
                    in_position = False

                depth -= 1
                if depth == 0:
                    if current_name == self.target_entity_name:
                        self._publish_position(position)
                    in_pose = False
                continue

            if line.startswith("name:"):
                current_name = line.split(":", 1)[1].strip().strip('"')
                continue

            if in_position and ":" in line:
                key, value = line.split(":", 1)
                key = key.strip()
                if key in position:
                    position[key] = float(value.strip())

            rclpy.spin_once(self, timeout_sec=0.0)

    def _publish_position(self, position: Dict[str, float]) -> None:
        msg = Float64MultiArray()
        msg.data = [position["x"], position["y"], position["z"]]
        self.publisher.publish(msg)


def main() -> None:
    rclpy.init()
    node = GazeboNamedPosePublisher()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
