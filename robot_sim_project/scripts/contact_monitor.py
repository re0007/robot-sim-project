#!/usr/bin/env python3
"""Publish coarse Gazebo contact sensor activity for the two gripper fingers."""

from __future__ import annotations

import json
import subprocess
import threading
import time
from typing import Dict

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class ContactMonitor(Node):
    def __init__(self) -> None:
        super().__init__("contact_monitor")
        self.left_topic = self.declare_parameter(
            "left_topic", "/color_sorting/left_finger_contact").value
        self.right_topic = self.declare_parameter(
            "right_topic", "/color_sorting/right_finger_contact").value
        self.timeout_seconds = float(self.declare_parameter("timeout_seconds", 0.25).value)
        self.last_contact: Dict[str, float] = {"left": 0.0, "right": 0.0}
        self.publisher = self.create_publisher(String, "/color_sorting/contact_state", 10)
        self.timer = self.create_timer(0.1, self._publish)
        self.processes: list[subprocess.Popen[str]] = []
        self.threads = [
            threading.Thread(target=self._watch_topic, args=("left", self.left_topic), daemon=True),
            threading.Thread(target=self._watch_topic, args=("right", self.right_topic), daemon=True),
        ]
        for thread in self.threads:
            thread.start()
        self.get_logger().info("Contact monitor ready: /color_sorting/contact_state")

    def _watch_topic(self, side: str, topic: str) -> None:
        while rclpy.ok():
            process = subprocess.Popen(
                ["gz", "topic", "-e", "-t", topic],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
            )
            self.processes.append(process)
            try:
                assert process.stdout is not None
                for line in process.stdout:
                    if not rclpy.ok():
                        break
                    text = line.strip()
                    if "contact {" in text or text.startswith("collision"):
                        self.last_contact[side] = time.monotonic()
            finally:
                process.terminate()
            time.sleep(0.5)

    def _publish(self) -> None:
        now = time.monotonic()
        left = now - self.last_contact["left"] < self.timeout_seconds
        right = now - self.last_contact["right"] < self.timeout_seconds
        msg = String()
        msg.data = json.dumps({
            "left_contact": left,
            "right_contact": right,
            "both_contact": left and right,
        }, sort_keys=True)
        self.publisher.publish(msg)

    def destroy_node(self) -> bool:
        for process in self.processes:
            process.terminate()
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = ContactMonitor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
